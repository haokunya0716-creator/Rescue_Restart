"""Build the firmware in this project as an isolated host executable."""
from dataclasses import dataclass
from pathlib import Path
import os
import re
import shutil
import subprocess

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent
INCLUDES = (
    "App_Task", "User_gx/Inc", "User_gx/App_Servo", "User_gx/App_Motor",
    "User_gx/App_LinePID", "User_gx/App_Protocol", "MyLib/Inc", "MyLib/DRV8701", "Core/Inc",
)


def clean_c(path):
    return re.sub(r"/\*.*?\*/|//[^\n]*", "", path.read_text(encoding="utf-8-sig", errors="replace"),
                  flags=re.S)


@dataclass(frozen=True)
class FirmwareBuild:
    executable: Path
    config_defines: dict[str, str]


def build(output):
    output.mkdir(parents=True)
    source = ROOT
    task_dir = source / "App_Task"
    logic = clean_c(task_dir / "App_Task.c")
    header = clean_c(task_dir / "App_Task.h")
    vision_path = task_dir / "app_task_vision.c"
    vision = clean_c(vision_path) if vision_path.is_file() else ""
    config_path = task_dir / "app_task_config.h"
    config = clean_c(config_path) if config_path.is_file() else ""
    defines = re.findall(r"^\s*#define[ \t]+((?:APP_TASK_|LINE_PID_|TASK_)\w+)[ \t]+([^\n]+)",
                         config + "\n" + header, flags=re.M)
    config_defines = {name: value.strip() for name, value in defines}

    def has_entry(name):
        return re.search(rf"\bvoid\s+{name}\s*\(", logic) is not None

    if not (has_entry("App_Task_Init") and has_entry("App_Task_Pro")):
        raise ValueError("当前工程缺少 App_Task_Init / App_Task_Pro 任务入口。")
    state_type = "TaskState"
    state_enum = re.search(rf"typedef\s+enum\s*\{{([^}}]+)\}}\s*{state_type}\b", logic + "\n" + header)
    if not state_enum or not re.search(r"\btask_state\b", logic):
        raise ValueError(f"当前工程没有兼容的 {state_type} / task_state，需适配宿主接口。")
    names = re.findall(r"(?:^|,)\s*(TASK_\w+)", state_enum.group(1))
    cases = "".join(f'case {name}: return "{name}";\n' for name in names)
    (output / "state_names.h").write_text(
        "static const char *Sim_StateName(int state) {\nswitch (state) {\n"
        + cases + 'default: return "UNKNOWN";\n}\n}\n', encoding="utf-8")
    flags = ("follow_forward", "arrive_frames", "green_waiting", "zone_missing", "zone_confirming")
    observed = [f"(!!{name} << {i})" for i, name in enumerate(flags)
                if re.search(r"\b" + name + r"\b", vision)]
    target = "target.track_id" if re.search(r"\bstatic\s+RescueObject\s+target\s*;", vision) else "0"
    (output / "vision_observers.h").write_text(
        f'int Sim_VisionFlags(void) {{ return {" | ".join(observed) or "0"}; }}\n'
        f"unsigned Sim_TargetId(void) {{ return {target}; }}\n", encoding="utf-8")

    exe = output / ("firmware.exe" if os.name == "nt" else "firmware")
    compiler = shutil.which(os.environ.get("CC", "gcc"))
    if compiler is None:
        raise ValueError("找不到电脑端 GCC。请把 GCC 加入 PATH，或用 CC 指定可执行文件。")
    c_files = [HERE / "bridge.c", HERE / "vision_probe.c",
               source / "User_gx/App_LinePID/app_line_pid.c", source / "User_gx/App_Motor/app_motor.c",
               source / "User_gx/App_Protocol/rescue_protocol.c", source / "MyLib/Src/pid.c",
               source / "User_gx/App_Servo/app_servo.c"]
    c_files += [p for p in sorted(task_dir.glob("*.c"))
                if p.name not in ("App_Task.c", "app_task_vision.c") and not p.stem.endswith("_test")]
    env = os.environ.copy()
    env["PATH"] = str(Path(compiler).parent) + os.pathsep + env.get("PATH", "")
    includes = [HERE, output, *(source / d for d in INCLUDES)]
    cmd = [compiler, "-std=c11", "-O0", "-Werror=implicit-function-declaration",
           f"-DSIM_HAS_VISION={int(vision_path.is_file())}",
           *(f"-I{d}" for d in includes), *(str(p) for p in c_files), "-lm", "-o", str(exe)]
    result = subprocess.run(cmd, capture_output=True, timeout=30, env=env)
    if result.returncode:
        detail = result.stderr.decode("utf-8", errors="replace").strip()[-2200:]
        raise ValueError(f"当前工程编译失败或宿主接口不兼容。\n{detail}")
    return FirmwareBuild(exe, config_defines)


@dataclass
class Output:
    number: int
    state: str
    left: float
    right: float
    cage: float
    camera: float
    lowered: bool
    view: int
    flags: int
    target: int
    frame: int
    count: int

    @classmethod
    def parse(cls, line):
        n, state, left, right, cage, camera, lowered, view, flags, target, frame, count = line.split()
        return cls(int(n), state, float(left), float(right), float(cage), float(camera),
                   bool(int(lowered)), int(view), int(flags), int(target), int(frame), int(count))


class Firmware:
    def __init__(self, executable):
        self.process = subprocess.Popen(
            [str(executable)], stdin=subprocess.PIPE, stdout=subprocess.PIPE,
            text=True, encoding="utf-8", errors="replace", bufsize=1,
            creationflags=subprocess.CREATE_NO_WINDOW if os.name == "nt" else 0,
        )

    def exchange(self, command):
        self.process.stdin.write(command + "\n")
        self.process.stdin.flush()
        logs = []
        while line := self.process.stdout.readline():
            if line.startswith("S "):
                return Output.parse(line[2:]), logs
            if line.startswith("L "):
                logs.append(line[2:].strip())
        raise RuntimeError("当前工程的任务程序退出，未返回仿真状态。")

    def close(self):
        # Kill only the child process belonging to this simulation.
        if self.process.poll() is None:
            self.process.kill()
        self.process.wait()
        try:
            self.process.stdin.close()
        except OSError:
            # The child has exited. Windows may reject flushing its input pipe;
            # preserve the original exchange error for the page and export.
            pass
        finally:
            self.process.stdout.close()


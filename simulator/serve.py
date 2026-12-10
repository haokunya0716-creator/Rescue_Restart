"""Run a local simulator for the firmware in this project only."""
import argparse
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
from pathlib import Path
from tempfile import TemporaryDirectory
from threading import Lock
from urllib.parse import urlsplit
import webbrowser

from firmware import HERE, ROOT, build
from world import CALIBRATION, CAMERA_MS, STARTS, STEP_MS, TYPES, ZONES, Run, contest_layout

ASSETS = {"/": ("index.html", "text/html"), "/app.js": ("app.js", "text/javascript"),
          "/style.css": ("style.css", "text/css")}


def number(value, low, high, name):
    if type(value) not in (float, int) or not low <= value <= high:
        raise ValueError(f"{name} 必须在 {low}～{high} 之间。")
    return value


def settings(data):
    pose = data["pose"]
    model = data["model"]
    if len(pose) != 3 or data["team"] not in ("red", "blue"):
        raise ValueError("请提供起点坐标、朝向和队伍。")
    if len(data["objects"]) > 100:
        raise ValueError("地图最多可摆放 100 个物块。")
    objects, ids = [], set()
    for item in data["objects"]:
        track = number(item["id"], 1, 999, "物块 ID")
        kind = item["type"]
        if track in ids or type(track) is not int or type(kind) is not int or kind not in TYPES:
            raise ValueError("物块 ID 重复或类型无效。")
        ids.add(track)
        objects.append({
            "id": track, "type": kind, "x": number(item["x"], 0, 300, "物块 X"),
            "y": number(item["y"], 0, 300, "物块 Y"), "angle": number(item["angle"], -360, 360, "物块角度"),
        })
    calibrated = {
        "wheelbase": number(model["wheelbase"], 8, 40, "轮距"),
        "cageWidth": number(model["cageWidth"], 2, 40, "前框宽度"),
        "cageNear": number(model["cageNear"], 5, 40, "前框近边"),
        "cageFar": number(model["cageFar"], 5, 45, "前框远边"),
    }
    if calibrated["cageFar"] <= calibrated["cageNear"]:
        raise ValueError("前框远边必须大于近边。")
    return {
        "pose": [number(pose[0], 0, 300, "起点 X"), number(pose[1], 0, 300, "起点 Y"),
                 number(pose[2], -360, 360, "小车朝向")],
        "model": calibrated, "team": data["team"], "objects": objects,
    }


class Replay:
    def __init__(self):
        self.lock = Lock()
        self.run_id = 0
        self.run = None
        self.scenario = None
        self.details = {}
        self.failed_report = {}
        self.error = None
        self.temp = None

    def close(self):
        if self.run:
            self.run.close()
            self.run = None
        self.scenario = None
        self.details.clear()
        self.failed_report.clear()
        self.error = None
        if self.temp:
            self.temp.cleanup()
            self.temp = None

    def start(self, data):
        scenario = settings(data)
        self.close()
        self.run_id += 1
        self.scenario = scenario
        self.temp = TemporaryDirectory(prefix="rescue-sil-")
        self.details = {"label": "当前工程", "source": str(ROOT)}
        try:
            firmware = build(Path(self.temp.name) / "build")
            self.details["configDefines"] = firmware.config_defines
            self.run = Run(firmware.executable, "当前工程 · " + ROOT.name, scenario)
        except (OSError, RuntimeError, ValueError) as exc:
            self.error = f"当前工程\n{exc}"
        except Exception as exc:
            self.error = f"当前工程\n构建或启动失败：{exc}"
        return {**self.snapshot(), "errors": {"current": self.error} if self.error else {}}

    def snapshot(self):
        return {"session": self.run_id, "runs": {"current": self.run.snapshot()} if self.run else {}}

    def diagnostic_report(self):
        if self.scenario is None:
            raise ValueError("当前没有可导出的运行，请先开始仿真。")
        report = self.details.copy()
        if self.run:
            report.update(self.run.diagnostic_report())
        report.update(self.failed_report)
        if self.error:
            report["error"] = self.error
        return {
            "format": "rescue-current-project-diagnostics-v1",
            "stepMs": STEP_MS, "cameraIntervalMs": CAMERA_MS,
            "poseFields": ["xCm", "yCm", "headingDegClockwise"],
            "boxFields": ["type", "trackId", "centerX", "centerY", "width", "height"],
            "scenario": self.scenario, "firmware": report,
        }

    def advance(self, count):
        errors = {}
        if self.run:
            try:
                for _ in range(count):
                    self.run.step()
            except (OSError, RuntimeError, ValueError) as exc:
                self.error = f"当前工程\n运行失败：{exc}"
                errors["current"] = self.error
                self.failed_report = self.run.diagnostic_report()
                self.run.close()
                self.run = None
        return {**self.snapshot(), "errors": errors}


def handler_for(replay, base):
    class Handler(BaseHTTPRequestHandler):
        def log_message(self, fmt, *args):
            pass

        def send_bytes(self, content, mime, status=200):
            self.send_response(status)
            self.send_header("Content-Type", mime + "; charset=utf-8")
            self.send_header("Content-Length", str(len(content)))
            self.send_header("Cache-Control", "no-store")
            self.send_header("X-Content-Type-Options", "nosniff")
            self.end_headers()
            self.wfile.write(content)

        def send_json(self, data, status=200):
            self.send_bytes(json.dumps(data, ensure_ascii=False).encode("utf-8"), "application/json", status)

        def local_request(self):
            return (self.headers.get("Host") == urlsplit(base).netloc and
                    self.headers.get("Origin") in (None, base))

        def do_GET(self):
            if not self.local_request():
                self.send_json({"error": f"请通过 {base} 访问。"}, 403)
                return
            path = urlsplit(self.path).path
            if path in ASSETS:
                name, mime = ASSETS[path]
                self.send_bytes((HERE / "web" / name).read_bytes(), mime)
            elif path == "/api/setup":
                self.send_json({
                    "source": str(ROOT),
                    "objects": contest_layout(), "zones": ZONES, "starts": STARTS, "model": CALIBRATION,
                    "types": TYPES,
                })
            else:
                self.send_json({"error": "找不到页面。"}, 404)

        def do_POST(self):
            if not self.local_request() or self.headers.get_content_type() != "application/json":
                self.send_json({"error": "仅接受本地网页发出的 JSON 请求。"}, 403)
                return
            try:
                size = number(int(self.headers.get("Content-Length", 0)), 1, 100_000, "请求大小")
                data = json.loads(self.rfile.read(size))
                with replay.lock:
                    if self.path == "/api/start":
                        result = replay.start(data)
                    elif data.get("session") != replay.run_id:
                        raise ValueError("这次运行已重置，请重新开始。")
                    elif self.path == "/api/step":
                        count = int(number(data["steps"], 1, 200, "步数"))
                        result = replay.advance(count)
                    elif self.path == "/api/export":
                        result = replay.diagnostic_report()
                    elif self.path == "/api/stop":
                        replay.close()
                        result = {}
                    else:
                        self.send_json({"error": "找不到该操作。"}, 404)
                        return
                self.send_json(result)
            except (TypeError, ValueError, KeyError, AttributeError) as exc:
                self.send_json({"error": str(exc)}, 400)

    return Handler


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", type=int, default=8765)
    parser.add_argument("--open", action="store_true", help="open the browser")
    args = parser.parse_args()
    if not (ROOT / "App_Task" / "App_Task.c").is_file():
        parser.error(f"当前工程缺少 App_Task/App_Task.c: {ROOT}")
    replay = Replay()
    base = f"http://127.0.0.1:{args.port}"
    with ThreadingHTTPServer(("127.0.0.1", args.port), handler_for(replay, base)) as server:
        print(f"Current project: {ROOT}", flush=True)
        print(f"Rescue simulator: {base}", flush=True)
        if args.open:
            webbrowser.open(base)
        try:
            server.serve_forever()
        except KeyboardInterrupt:
            pass
        finally:
            with replay.lock:
                replay.close()


if __name__ == "__main__":
    main()


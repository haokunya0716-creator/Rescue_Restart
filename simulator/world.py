"""Ideal planar differential drive and virtual camera for Figure 6."""
from collections import deque
from dataclasses import asdict
from math import cos, degrees, hypot, radians, sin
from firmware import Firmware

FIELD = 300.0  # cm, origin at upper left, positive angles clockwise on the map
STEP_MS = 10
CAMERA_MS = 40
DIAGNOSTIC_LIMIT = 12000
STARTS = [(15, 15, 45), (285, 15, 135), (15, 285, -45), (285, 285, -135)]
ZONES = [
    {"type": 5, "x": 117, "y": 0, "w": 66, "h": 36, "left": 10, "right": 11},
    {"type": 6, "x": 117, "y": 264, "w": 66, "h": 36, "left": 13, "right": 12},
]
CALIBRATION = {"wheelbase": 16, "cageWidth": 14, "cageNear": 15, "cageFar": 21}
TYPES = {
    1: ("普通物资", 4, 4), 2: ("核心物资", 4, 4),
    3: ("伤员", 8, 4), 4: ("危险物块", 4, 4),
}


def contest_layout():
    # Figure 6 enlarged diagram: six 4 cm columns and four 4 cm rows.
    grid = [
        (3, 0, 0, 8), (2, 2, 0, 4), (4, 3, 0, 4), (3, 4, 0, 8),
        (4, 0, 1, 4), *((1, col, 1, 4) for col in range(1, 5)), (2, 5, 1, 4),
        (2, 0, 2, 4), *((1, col, 2, 4) for col in range(1, 5)), (4, 5, 2, 4),
        (3, 0, 3, 8), (4, 2, 3, 4), (2, 3, 3, 4), (3, 4, 3, 8),
    ]
    triangles = iter((-90, 0, 180, 90))
    return [
        {"id": i, "type": kind, "x": 138 + col * 4 + width / 2, "y": 144 + row * 4,
         "angle": next(triangles) if kind == 2 else 0}
        for i, (kind, col, row, width) in enumerate(grid, start=1)
    ]


def scene_zones():
    # Report complete regions, their subdivisions, and the divider.
    for zone in ZONES:
        y = zone["y"] + 18
        yield zone["type"], 1000 + zone["type"], 150, y, 66, 36
        yield zone["left"], 1000 + zone["left"], 134.5, y, 29, 30
        yield zone["right"], 1000 + zone["right"], 165.5, y, 29, 30
        yield 8, 1100 + zone["type"], 150, y, 2, 30


def stage(output):
    names = {
        "TASK_WAIT_START": "等待按键启动",
        "TASK_TURN_45": "起步转向",
        "TASK_FORWARD": "出发直行",
        "TASK_START_WAIT_FRAME_DOWN": "等待前框落下",
        "TASK_START_ALIGN_BLOCKS": "对准物块中心",
        "TASK_FORWARD_SECOND": "第二段直行",
        "TASK_START_TURN_90": "第二段直行后左转 90°",
        "TASK_START_FORWARD_AFTER_TURN": "左转后定时前进",
        "TASK_START_BACKWARD": "起步定时后退",
        "TASK_FIND_FIVE_FIRST": "首次寻找物块",
        "TASK_FIND_FIVE": "寻找物块",
        "TASK_FIND_SAFE": "寻找安全区",
    }
    return names.get(output.state, output.state)


class Run:
    def __init__(self, exe, label, settings):
        self.label = label
        self.model = settings["model"]
        self.x, self.y, heading = settings["pose"]
        self.heading = radians(heading)
        self.objects = [dict(item) for item in settings["objects"]]
        self.held = {}
        self.distance_l = self.distance_r = 0.0
        self.ms = 0
        self.logs = deque(maxlen=100)
        self.events = deque(maxlen=80)
        self.trace = deque([(self.x, self.y)], maxlen=2200)
        self.boxes = []
        self.camera_view = None
        self.diagnostics = deque(maxlen=DIAGNOSTIC_LIMIT)
        self.diagnostics_dropped = 0
        self.previous_signals = None
        self.last_stage = None
        self.firmware = Firmware(exe)
        try:
            self.update(f"s {int(settings['team'] == 'blue')} {-heading}")
        except Exception:
            self.firmware.close()
            raise

    def local(self, x, y):
        dx, dy = x - self.x, y - self.y
        return dx * cos(self.heading) + dy * sin(self.heading), -dx * sin(self.heading) + dy * cos(self.heading)

    def project(self, kind, track, x, y, width, height):
        forward, right = self.local(x, y)
        if forward <= 0:
            return None
        scale = 420 / (forward + 4)
        px, py = 360 + right * scale, 30 + 8500 / (forward + 4)
        if not (0 <= px < 640 and 0 <= py < 480):
            return None
        return [kind, track, min(639, round(px)), min(479, round(py)),
                min(640, max(1, round(width * scale))), min(480, max(1, round(height * scale)))]

    def read_camera(self):
        hits = [
            box for kind, track, x, y, w, h in scene_zones()
            if (box := self.project(kind, track, x, y, w, h))
        ]
        for item in self.objects:
            w, h = TYPES[item["type"]][1:]
            rotated = radians(item["angle"]) - self.heading
            width = w * abs(sin(rotated)) + h * abs(cos(rotated))
            box = self.project(item["type"], item["id"], item["x"], item["y"], width, 4)
            if box:
                hits.append(box)
        return hits

    def update(self, command):
        previous = getattr(self, "out", None)
        self.out, lines = self.firmware.exchange(command)
        events = []
        for line in lines:
            self.logs.appendleft({"ms": self.ms, "message": line})
        if not previous or previous.lowered != self.out.lowered:
            if self.out.lowered:
                for item in self.objects:
                    fwd, right = self.local(item["x"], item["y"])
                    if self.model["cageNear"] <= fwd <= self.model["cageFar"] and abs(right) <= self.model["cageWidth"] / 2:
                        self.held[item["id"]] = (fwd, right, item["angle"] - degrees(self.heading))
                events.append(f"已落框 · 模型圈住 {len(self.held)} 件")
            else:
                self.held.clear()
                if previous:
                    events.append("抬框 · 释放模型中的物块")
        current = stage(self.out)
        if current != self.last_stage:
            self.last_stage = current
            events.append(current)
        for message in events:
            self.events.appendleft({"ms": self.ms, "message": message})
        self.record_diagnostics(events, lines)

    def diagnostic_signals(self):
        target_box = next((box for box in self.boxes[:self.out.count] if box[1] == self.out.target), None)
        return {
            "state": self.out.state, "stateNumber": self.out.number, "stage": self.last_stage,
            "wheelCmS": [round(self.out.left, 3), round(self.out.right, 3)],
            "targetId": self.out.target, "targetBox": target_box,
            "expectedView": self.out.view, "cameraView": self.camera_view,
            "reportedCount": self.out.count, "detectedCount": len(self.boxes),
            "visionFlags": self.out.flags, "cageAngle": self.out.cage, "cameraAngle": self.out.camera,
            "held": list(self.held),
        }

    def diagnostic_record(self, signals):
        return {
            "ms": self.ms, "pose": [round(self.x, 3), round(self.y, 3), round(degrees(self.heading), 3)],
            "frame": self.out.frame, **signals,
        }

    def record_diagnostics(self, events, lines):
        signals = self.diagnostic_signals()
        # Keep changes and firmware messages, plus a periodic record of a steady wait.
        if signals == self.previous_signals and not events and not lines and self.ms % 1000 != 0:
            return
        record = self.diagnostic_record(signals)
        if events:
            record["events"] = events
        if lines:
            record["firmwareLog"] = lines
        if len(self.diagnostics) == self.diagnostics.maxlen:
            self.diagnostics_dropped += 1
        self.diagnostics.append(record)
        self.previous_signals = signals

    def diagnostic_report(self):
        return {
            "latest": self.diagnostic_record(self.diagnostic_signals()),
            "lastReportedBoxes": self.boxes[:self.out.count],
            "recordsDropped": self.diagnostics_dropped,
            "records": list(self.diagnostics),
        }

    def step(self):
        left = self.out.left * STEP_MS / 1000
        right = self.out.right * STEP_MS / 1000
        delta = (left - right) / self.model["wheelbase"]
        advance = (left + right) / 2
        # Integrate a constant-rate arc over the control interval.
        arc = sin(delta / 2) / (delta / 2) if delta else 1.0
        self.x += advance * arc * cos(self.heading + delta / 2)
        self.y += advance * arc * sin(self.heading + delta / 2)
        self.heading = (self.heading + delta + radians(180)) % radians(360) - radians(180)
        self.distance_l += left
        self.distance_r += right
        self.ms += STEP_MS
        for item in self.objects:
            if item["id"] in self.held:
                fwd, right_cm, angle = self.held[item["id"]]
                item["x"] = self.x + fwd * cos(self.heading) - right_cm * sin(self.heading)
                item["y"] = self.y + fwd * sin(self.heading) + right_cm * cos(self.heading)
                item["angle"] = angle + degrees(self.heading)
        command = f"t {self.ms} {-degrees(self.heading)} {self.distance_l} {self.distance_r}"
        if self.ms % CAMERA_MS == 0:
            self.camera_view = self.out.view
            self.boxes = self.read_camera()
            payload = " ".join(" ".join(map(str, box)) for box in self.boxes)
            command += f" {len(self.boxes)} {payload}"
        else:
            command += " -1"
        self.update(command)
        last_x, last_y = self.trace[-1]
        if hypot(self.x - last_x, self.y - last_y) >= 1:
            self.trace.append((round(self.x, 2), round(self.y, 2)))

    def snapshot(self):
        return {
            **asdict(self.out), "label": self.label, "ms": self.ms, "stage": self.last_stage,
            "pose": [self.x, self.y, degrees(self.heading)], "objects": self.objects,
            "held": list(self.held),
            "trace": list(self.trace), "boxes": self.boxes[:self.out.count], "totalBoxes": len(self.boxes),
            "events": list(self.events), "logs": list(self.logs),
            "outside": not (0 <= self.x <= FIELD and 0 <= self.y <= FIELD),
        }

    def close(self):
        self.firmware.close()


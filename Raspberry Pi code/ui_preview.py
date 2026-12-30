"""
Rainbringer MK-2 - UI preview on a PC (no Pi, no servos, no camera needed)

Runs the real turret_vision.py control panel with pretend hardware:
  - a drawn scene with a bottle that drifts left and right (the "camera")
  - a fake detector that reports that bottle (and a person, with --person)
  - fake servos and relay that just remember their values

Use it to work on the web page (UI/UX). Nothing physical moves or fires.

Run (from the project folder):
    .venv\\Scripts\\python.exe "Raspberry Pi code\\ui_preview.py"
then open http://localhost:8000

Options:
    --port 8001     use another port
    --person        a person walks through every 20 s (to see the no-fire warning)
"""
import argparse
import math
import os
import sys
import time
import types

import cv2
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
DATA = os.path.join(HERE, "preview_data")     # calibration/settings for the preview only


# ---------- fake servo driver + relay (imported by turret_vision.Hardware) ----------
class _Servo:
    def __init__(self):
        self.angle = None

    def set_pulse_width_range(self, lo, hi):
        pass


class _ServoKit:
    def __init__(self, channels=16, frequency=50):
        self.servo = [_Servo() for _ in range(channels)]


class _OutputDevice:
    def __init__(self, pin, active_high=True, initial_value=False):
        self.value = 1 if initial_value else 0

    def on(self):
        self.value = 1

    def off(self):
        self.value = 0

    def close(self):
        self.value = 0


sys.modules["adafruit_servokit"] = types.SimpleNamespace(ServoKit=_ServoKit)
sys.modules["gpiozero"] = types.SimpleNamespace(OutputDevice=_OutputDevice)

sys.path.insert(0, HERE)
import turret_vision as tv  # noqa: E402  (must come after the fakes above)

COCO = ["person", "bicycle", "car", "motorcycle", "airplane", "bus", "train", "truck", "boat", "traffic light",
        "fire hydrant", "stop sign", "parking meter", "bench", "bird", "cat", "dog", "horse", "sheep", "cow",
        "elephant", "bear", "zebra", "giraffe", "backpack", "umbrella", "handbag", "tie", "suitcase", "frisbee",
        "skis", "snowboard", "sports ball", "kite", "baseball bat", "baseball glove", "skateboard", "surfboard",
        "tennis racket", "bottle", "wine glass", "cup", "fork", "knife", "spoon", "bowl", "banana", "apple",
        "sandwich", "orange", "broccoli", "carrot", "hot dog", "pizza", "donut", "cake", "chair", "couch",
        "potted plant", "bed", "dining table", "toilet", "tv", "laptop", "mouse", "remote", "keyboard",
        "cell phone", "microwave", "oven", "toaster", "sink", "refrigerator", "book", "clock", "vase", "scissors",
        "teddy bear", "hair drier", "toothbrush"]


class Scene:
    """Draws the pretend camera picture and knows where everything is in it."""

    def __init__(self, person):
        self.t0 = time.time()
        self.person = person
        self.boxes = []
        W, H = tv.FRAME_W, tv.FRAME_H
        bg = np.zeros((H, W, 3), np.uint8)
        horizon = int(H * 0.55)
        for y in range(H):                     # sky -> grass gradient (BGR)
            if y < horizon:
                k = y / horizon
                bg[y] = (235 - 40 * k, 205 - 30 * k, 160 - 30 * k)
            else:
                k = (y - horizon) / (H - horizon)
                bg[y] = (60 - 20 * k, 140 - 40 * k, 70 - 20 * k)
        cv2.rectangle(bg, (90, horizon - 150), (330, horizon), (120, 120, 140), -1)     # shed
        cv2.rectangle(bg, (980, horizon - 60), (1200, horizon + 10), (40, 70, 110), -1)  # fence
        self.bg = bg

    def frame(self):
        t = time.time() - self.t0
        img = self.bg.copy()
        boxes = []
        # bottle drifting left/right on a table-ish spot
        cx = int(tv.FRAME_W / 2 + 330 * math.sin(t * 0.35))
        cy = int(tv.FRAME_H * 0.6 + 25 * math.sin(t * 0.8))
        w, h = 46, 130
        x1, y1 = cx - w // 2, cy - h // 2
        cv2.rectangle(img, (x1, y1 + 30), (x1 + w, y1 + h), (60, 160, 60), -1)                     # body
        cv2.rectangle(img, (x1 + 12, y1), (x1 + w - 12, y1 + 32), (60, 160, 60), -1)                # neck
        cv2.rectangle(img, (x1 + 12, y1 - 8), (x1 + w - 12, y1 + 2), (230, 230, 230), -1)           # cap
        cv2.rectangle(img, (x1 + 4, y1 + 60), (x1 + w - 4, y1 + 95), (240, 240, 240), -1)           # label
        boxes.append((39, 0.86, (x1 - 2, y1 - 10, x1 + w + 2, y1 + h + 2)))
        # optional person walking through every 20 s for 6 s
        if self.person and (t % 20) < 6:
            px = int(-120 + (t % 20) / 6 * (tv.FRAME_W + 240))
            top, bot = int(tv.FRAME_H * 0.25), int(tv.FRAME_H * 0.92)
            cv2.circle(img, (px, top + 30), 28, (150, 170, 210), -1)
            cv2.rectangle(img, (px - 40, top + 60), (px + 40, bot - 150), (90, 60, 160), -1)
            cv2.rectangle(img, (px - 35, bot - 150), (px + 35, bot), (70, 50, 40), -1)
            boxes.append((0, 0.91, (px - 45, top, px + 45, bot)))
        img = cv2.GaussianBlur(img, (3, 3), 0)
        self.boxes = boxes
        return img


class FakeCamera:
    def __init__(self, scene):
        self.scene = scene
        self.last = 0.0

    def capture_array(self):
        wait = 1 / 20 - (time.time() - self.last)      # about 20 fps, like the Pi
        if wait > 0:
            time.sleep(wait)
        self.last = time.time()
        return self.scene.frame()

    def stop(self):
        pass


class FakeDetector:
    def __init__(self, scene):
        self.scene = scene
        self.names = dict(enumerate(COCO))

    def detect(self, frame):
        return list(self.scene.boxes)


def main():
    ap = argparse.ArgumentParser(description="Rainbringer MK-2 control panel preview with pretend hardware")
    ap.add_argument("--port", type=int, default=8000)
    ap.add_argument("--person", action="store_true", help="a person walks through every 20 s")
    args = ap.parse_args()

    os.makedirs(DATA, exist_ok=True)
    tv.CALIB_FILE = os.path.join(DATA, "turret_calib.json")
    tv.SETTINGS_FILE = os.path.join(DATA, "turret_settings.json")
    tv.PORT = args.port
    tv.cpu_temp = lambda: 48.5
    tv.local_ip = lambda: "localhost"
    # pinctrl / hostname don't exist on a PC
    tv.subprocess = types.SimpleNamespace(run=lambda *a, **k: types.SimpleNamespace(stdout="", returncode=0))

    scene = Scene(args.person)
    tv.make_camera = lambda: FakeCamera(scene)
    tv.Detector = lambda: FakeDetector(scene)
    tv.log("UI PREVIEW - pretend camera and hardware, nothing physical moves")
    tv.main()


if __name__ == "__main__":
    main()

#!/usr/bin/env python3
"""
Coyote deterrent water turret for Raspberry Pi 5 + Camera Module 3

Modes:
  PATROL  - step-and-stare: pan to a spot, settle, watch for motion, move on
  CONFIRM - send one photo to Gemini: is it a coyote, and where?
  ENGAGE  - OpenCV tracker follows the animal, servos keep it centred,
            relay opens the valve while it's in the crosshairs
  SEARCH  - target lost: hold and watch nearby, re-engage or return to patrol

Testing: leave USE_SERVOS and SPRAY_ENABLED as False to try it with just
the camera. Show a coyote photo on your phone to test the CONFIRM step.
"""
import datetime
import json
import os
import time

import cv2
import numpy as np
from picamera2 import Picamera2
from libcamera import controls
from google import genai
from google.genai import types

# ======================= SETTINGS =======================
# --- Testing switches ---
USE_SERVOS = False        # True once the PCA9685 + servos are wired
SPRAY_ENABLED = False     # True once the relay + valve are wired and tested

# --- Camera ---
FRAME_W, FRAME_H = 640, 480

# --- Servos (PCA9685 channels and limits, in degrees) ---
PAN_CH, TILT_CH = 0, 1
PAN_MIN, PAN_MAX = 10, 170
TILT_MIN, TILT_MAX = 60, 120
PAN_INVERT = False        # flip if it turns the wrong way left/right
TILT_INVERT = False       # flip if it tilts the wrong way up/down

# --- Patrol (step-and-stare) ---
PATROL_PAN_ANGLES = [30, 60, 90, 120, 150]
PATROL_TILT = 90
SETTLE_SECONDS = 1.0      # wait after moving before watching
WATCH_SECONDS = 2.5       # how long to watch at each stop

# --- Motion detection ---
MOTION_THRESHOLD = 25     # brightness change that counts as motion
MIN_MOTION_AREA = 1500    # ignore moving blobs smaller than this (pixels)
IGNORE_TOP_FRACTION = 0.0 # e.g. 0.25 ignores the top quarter (trees, sky)

# --- Gemini ---
GEMINI_MODEL = "gemini-flash-lite-latest"
MIN_SECONDS_BETWEEN_CALLS = 6   # stay under free-tier per-minute limits
MAX_CALLS_PER_DAY = 900         # stop calling before the daily limit

# --- Engage ---
AIM_GAIN_DEG = 3.0        # max degrees moved per frame toward the target
CENTRE_DEADZONE = 0.15    # how close to centre counts as "on target"
RECHECK_SECONDS = 10      # re-confirm with Gemini this often while engaging
LOST_FRAMES_LIMIT = 15    # frames without the target before giving up
MAX_SPRAY_SECONDS = 10    # longest continuous spray
SPRAY_REST_SECONDS = 5    # pause after hitting the spray limit
SEARCH_SECONDS = 5        # how long to look around after losing the target

# --- Never spray while pan is inside these ranges (degrees) ---
NO_FIRE_PAN_RANGES = [(160, 180)]

# --- Relay ---
RELAY_GPIO = 17
RELAY_ACTIVE_LOW = True   # most relay modules switch on when the pin is LOW

# --- Snapshots of confirmed coyotes ---
EVENT_DIR = os.path.expanduser("~/turret_events")
# ========================================================

PROMPT = """You are the spotter for a humane water-sprinkler deterrent that protects chickens.
Look at this image. Is there a coyote or fox in it?
Chickens, domestic dogs, cats, and people are NOT targets.
Reply with ONLY JSON in this form:
{"coyote": true or false, "box": [ymin, xmin, ymax, xmax] or null, "what": "short description"}
Box coordinates are 0-1000, relative to the image size. Use null for box if there is no coyote or fox."""


def log(msg):
    print(f"[{datetime.datetime.now():%H:%M:%S}] {msg}", flush=True)


# ---------------------- Hardware ----------------------
class Turret:
    def __init__(self):
        self.kit = None
        if USE_SERVOS:
            from adafruit_servokit import ServoKit
            self.kit = ServoKit(channels=16)
        self.pan = PATROL_PAN_ANGLES[0]
        self.tilt = PATROL_TILT
        self.move_to(self.pan, self.tilt)

    def move_to(self, pan, tilt):
        self.pan = float(np.clip(pan, PAN_MIN, PAN_MAX))
        self.tilt = float(np.clip(tilt, TILT_MIN, TILT_MAX))
        if self.kit:
            self.kit.servo[PAN_CH].angle = self.pan
            self.kit.servo[TILT_CH].angle = self.tilt

    def nudge(self, dpan, dtilt):
        if PAN_INVERT:
            dpan = -dpan
        if TILT_INVERT:
            dtilt = -dtilt
        self.move_to(self.pan + dpan, self.tilt + dtilt)


class Valve:
    def __init__(self):
        self.dev = None
        if SPRAY_ENABLED:
            from gpiozero import OutputDevice
            self.dev = OutputDevice(RELAY_GPIO, active_high=not RELAY_ACTIVE_LOW,
                                    initial_value=False)
        self.is_open = False
        self.opened_at = 0.0
        self.rest_until = 0.0

    def open(self):
        now = time.time()
        if now < self.rest_until:
            self.close()
            return
        if not self.is_open:
            self.is_open = True
            self.opened_at = now
            log("SPRAY ON" if self.dev else "SPRAY ON (simulated)")
            if self.dev:
                self.dev.on()
        elif now - self.opened_at > MAX_SPRAY_SECONDS:
            self.close()
            self.rest_until = now + SPRAY_REST_SECONDS
            log("Spray limit reached, resting")

    def close(self):
        if self.is_open:
            log("SPRAY OFF")
        self.is_open = False
        if self.dev:
            self.dev.off()


def fire_allowed(pan):
    return not any(lo <= pan <= hi for lo, hi in NO_FIRE_PAN_RANGES)


# ---------------------- Camera ----------------------
def make_camera():
    cam = Picamera2()
    cfg = cam.create_video_configuration(
        main={"size": (FRAME_W, FRAME_H), "format": "RGB888"})
    cam.configure(cfg)
    cam.start()
    try:
        cam.set_controls({"AfMode": controls.AfModeEnum.Continuous})
    except Exception:
        pass
    time.sleep(1)
    return cam


def grab(cam):
    return cam.capture_array()  # BGR order, ready for OpenCV


# ---------------------- Motion detection ----------------------
def prep(frame):
    gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
    return cv2.GaussianBlur(gray, (21, 21), 0)


def find_motion(prev, cur):
    diff = cv2.absdiff(prev, cur)
    _, th = cv2.threshold(diff, MOTION_THRESHOLD, 255, cv2.THRESH_BINARY)
    if IGNORE_TOP_FRACTION > 0:
        th[: int(FRAME_H * IGNORE_TOP_FRACTION), :] = 0
    th = cv2.dilate(th, None, iterations=2)
    contours, _ = cv2.findContours(th, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    big = [c for c in contours if cv2.contourArea(c) >= MIN_MOTION_AREA]
    if not big:
        return None
    return cv2.boundingRect(max(big, key=cv2.contourArea))


def watch(cam, seconds):
    """Watch with the turret still. Returns a motion box or None."""
    prev = prep(grab(cam))
    end = time.time() + seconds
    while time.time() < end:
        cur = prep(grab(cam))
        box = find_motion(prev, cur)
        if box:
            return box
        prev = cur
    return None


# ---------------------- Gemini spotter ----------------------
class Spotter:
    def __init__(self):
        self.client = genai.Client()  # reads GEMINI_API_KEY
        self.last_call = 0.0
        self.day = datetime.date.today()
        self.calls_today = 0

    def wait_turn(self):
        wait = MIN_SECONDS_BETWEEN_CALLS - (time.time() - self.last_call)
        if wait > 0:
            time.sleep(wait)

    def check(self, frame):
        """Returns the coyote's box (x, y, w, h) in pixels, or None."""
        today = datetime.date.today()
        if today != self.day:
            self.day, self.calls_today = today, 0
        if self.calls_today >= MAX_CALLS_PER_DAY:
            log("Daily Gemini limit reached, not checking")
            return None

        ok, jpg = cv2.imencode(".jpg", frame)
        if not ok:
            return None
        self.last_call = time.time()
        self.calls_today += 1
        try:
            resp = self.client.models.generate_content(
                model=GEMINI_MODEL,
                contents=[types.Part.from_bytes(data=jpg.tobytes(), mime_type="image/jpeg"),
                          PROMPT],
                config=types.GenerateContentConfig(response_mime_type="application/json"),
            )
            d = json.loads(resp.text)
        except Exception as e:
            log(f"Gemini error: {e}")
            return None

        log(f"Gemini ({self.calls_today} today): {d}")
        box = d.get("box")
        if not d.get("coyote") or not box or len(box) != 4:
            return None
        ymin, xmin, ymax, xmax = box
        x, y = int(xmin / 1000 * FRAME_W), int(ymin / 1000 * FRAME_H)
        w, h = int((xmax - xmin) / 1000 * FRAME_W), int((ymax - ymin) / 1000 * FRAME_H)
        if w < 5 or h < 5:
            return None
        return (x, y, w, h)


def save_event(frame, box):
    x, y, w, h = box
    img = frame.copy()
    cv2.rectangle(img, (x, y), (x + w, y + h), (0, 0, 255), 2)
    path = os.path.join(EVENT_DIR, f"{datetime.datetime.now():%Y-%m-%d_%H-%M-%S}.jpg")
    cv2.imwrite(path, img)
    log(f"Saved snapshot: {path}")


# ---------------------- Tracking ----------------------
def make_tracker():
    for name in ("TrackerCSRT_create", "TrackerKCF_create", "TrackerMIL_create"):
        for mod in (cv2, getattr(cv2, "legacy", None)):
            if mod is not None and hasattr(mod, name):
                return getattr(mod, name)()
    raise RuntimeError("No OpenCV tracker available")


def engage(cam, turret, valve, spotter, frame, box):
    """Track and spray until the target is lost or no longer a coyote."""
    tracker = make_tracker()
    tracker.init(frame, tuple(box))
    last_check = time.time()
    lost = 0

    while True:
        frame = grab(cam)
        ok, b = tracker.update(frame)
        if not ok:
            lost += 1
            valve.close()
            if lost > LOST_FRAMES_LIMIT:
                log("Target lost")
                return
            continue
        lost = 0

        x, y, w, h = b
        ex = ((x + w / 2) - FRAME_W / 2) / (FRAME_W / 2)  # -1 left .. +1 right
        ey = ((y + h / 2) - FRAME_H / 2) / (FRAME_H / 2)  # -1 top  .. +1 bottom
        on_target = abs(ex) < CENTRE_DEADZONE and abs(ey) < CENTRE_DEADZONE

        if not on_target:
            turret.nudge(ex * AIM_GAIN_DEG, -ey * AIM_GAIN_DEG)

        if on_target and fire_allowed(turret.pan):
            valve.open()
        else:
            valve.close()

        if time.time() - last_check > RECHECK_SECONDS:
            valve.close()
            spotter.wait_turn()
            frame = grab(cam)
            again = spotter.check(frame)
            if again is None:
                log("Re-check: no coyote, standing down")
                return
            tracker = make_tracker()
            tracker.init(frame, tuple(again))
            last_check = time.time()


# ---------------------- Main loop ----------------------
def main():
    os.makedirs(EVENT_DIR, exist_ok=True)
    cam = make_camera()
    turret = Turret()
    valve = Valve()
    spotter = Spotter()
    log(f"Turret started (servos {'ON' if USE_SERVOS else 'OFF'}, "
        f"spray {'ON' if SPRAY_ENABLED else 'OFF'})")

    # Back-and-forth sweep, e.g. 30,60,90,120,150,120,90,60
    sweep = PATROL_PAN_ANGLES + PATROL_PAN_ANGLES[-2:0:-1]
    i = 0
    try:
        while True:
            # PATROL
            angle = sweep[i % len(sweep)]
            i += 1
            turret.move_to(angle, PATROL_TILT)
            time.sleep(SETTLE_SECONDS)
            if watch(cam, WATCH_SECONDS) is None:
                continue

            # CONFIRM
            log(f"Motion at pan {turret.pan:.0f}, asking Gemini")
            spotter.wait_turn()
            frame = grab(cam)
            target = spotter.check(frame)

            # ENGAGE / SEARCH, repeated while coyotes keep showing up
            while target is not None:
                log("COYOTE CONFIRMED, engaging")
                save_event(frame, target)
                engage(cam, turret, valve, spotter, frame, target)
                valve.close()

                log("Searching nearby")
                time.sleep(SETTLE_SECONDS)
                if watch(cam, SEARCH_SECONDS) is None:
                    break
                spotter.wait_turn()
                frame = grab(cam)
                target = spotter.check(frame)

            log("Back to patrol")
    except KeyboardInterrupt:
        log("Stopping")
    finally:
        valve.close()
        cam.stop()


if __name__ == "__main__":
    main()

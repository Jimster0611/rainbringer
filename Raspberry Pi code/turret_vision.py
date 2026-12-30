#!/usr/bin/env python3
"""
Water-bottle turret - Raspberry Pi 5 + Camera Module 3 (fixed on the base)
+ PCA9685 (pan ch 0, tilt ch 4) + relay on GPIO17.

Open the control panel in a browser on your PC:   http://<pi-address>:8000

Two modes (switch on the web page):
  MANUAL - mouse control: the gun points wherever your mouse is on the video,
           hold the RIGHT mouse button to squirt. Left-click locks/unlocks the aim,
           arrow keys fine-tune it. Also used to calibrate the aim: put the target
           in view, steer the real gun onto it, lock, press "Save aim point".
  AUTO   - YOLO finds a bottle, the gun follows it. With firing ARMED it squirts
           once the aim has settled; with firing SAFE it only aims.

It never fires while a person is in view, in either mode.
"""
import json
import os
import subprocess
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import parse_qs, urlparse

import cv2
import numpy as np

# ============================ SETTINGS ============================
# --- Camera ---
FRAME_W, FRAME_H = 1280, 720         # full 16:9 sensor view
HFLIP, VFLIP = False, False          # set True if the picture is mirrored / upside down
HFOV, VFOV = 66.0, 41.0              # Camera Module 3 standard lens (wide lens: 102, 67)

# --- Detector ---
MODEL_PATH = os.path.expanduser("~/yolo11n_ncnn_model")   # made by the one-time export
IMGSZ = 320                          # must match the export size
TARGET_CLASS = 39                    # default target: COCO "bottle" (change it from the web page)
PERSON_CLASS = 0                     # COCO "person" - never a target, and never fire while one is in view
SETTINGS_FILE = os.path.expanduser("~/turret_settings.json")   # remembers the chosen target
CONF = 0.35                          # minimum detection confidence

# --- Servos (servo angle numbers you tested) ---
PAN_CH, TILT_CH = 0, 4
PAN_CENTER, PAN_MIN, PAN_MAX = 60, 30, 90       # bigger number = gun turns LEFT
TILT_CENTER, TILT_MIN, TILT_MAX = 37, 27, 50    # bigger number = gun tilts UP, 37 = level, 27 = 10 deg down
PAN_SPEED, TILT_SPEED = 30.0, 15.0              # auto-aim speed, degrees per second
PAN_IDLE_RELEASE = 1.0       # seconds still before the pan servo goes limp (stops the turntable grinding)

# --- Manual driving ---
MANUAL_PAN_SPEED, MANUAL_TILT_SPEED = 60.0, 40.0   # how fast the gun follows the mouse, degrees per second
MANUAL_NUDGE = 0.5           # degrees per arrow-key step (fine-tuning)
MANUAL_FIRE_HOLD = 0.35      # relay stays on this long after each "fire" message (holding keeps it on)
MAX_CONTINUOUS_FIRE = 6.0    # never squirt longer than this in one go

# --- Auto targeting ---
CONFIRM_FRAMES = 5           # bottle must be seen this many frames in a row before aiming
LOST_SECONDS = 2.0           # give up this long after the bottle disappears
SETTLE_SECONDS = 0.5         # aim must be steady this long before firing
AIM_TOLERANCE = 1.0          # degrees - how close counts as "on target"
SMOOTHING = 0.4              # 0..1, higher = follows the bottle faster but jitterier
FIRE_SECONDS = 1.5           # length of each automatic squirt
COOLDOWN_SECONDS = 5.0       # wait between automatic squirts

# --- Relay / water gun ---
RELAY_PIN = 17
RELAY_ACTIVE_LOW = True

# --- Other ---
PORT = 8000
START_MODE = "manual"        # "manual" or "auto" (auto always starts in STANDBY)
CALIB_FILE = os.path.expanduser("~/turret_calib.json")
MODES = ("manual", "auto")
# what Auto does: standby = rests in the middle, ignores targets; lock = follows the target, never fires;
# fire = follows the target and squirts once it's on it. Auto always starts in standby.
AUTO_LEVELS = ("standby", "lock", "fire")
# ==================================================================


def clamp(v, lo, hi):
    return max(lo, min(hi, v))


def log(msg):
    print(time.strftime("[%H:%M:%S] ") + msg, flush=True)


def cpu_temp():
    try:
        with open("/sys/class/thermal/thermal_zone0/temp") as f:
            return round(int(f.read()) / 1000, 1)
    except (OSError, ValueError):
        return None


# ------------------------------ hardware ------------------------------
class Hardware:
    def __init__(self):
        from adafruit_servokit import ServoKit
        from gpiozero import OutputDevice

        self.kit = ServoKit(channels=16, frequency=50)
        for ch in (PAN_CH, TILT_CH):
            self.kit.servo[ch].set_pulse_width_range(610, 2390)
        self.relay = OutputDevice(RELAY_PIN, active_high=not RELAY_ACTIVE_LOW, initial_value=False)
        self.lock = threading.RLock()
        self.firing_until = 0.0
        self.fire_started = 0.0
        self.pan_live = False
        self.last_pan_move = time.time()
        self.write_pan(PAN_CENTER)
        self.write_tilt(TILT_CENTER)

    def write_pan(self, angle):
        new = clamp(float(angle), PAN_MIN, PAN_MAX)
        if not self.pan_live or abs(new - getattr(self, "pan", new + 1)) > 1e-6:
            self.last_pan_move = time.time()
        self.pan = new
        self.kit.servo[PAN_CH].angle = self.pan
        self.pan_live = True

    def write_tilt(self, angle):
        self.tilt = clamp(float(angle), TILT_MIN, TILT_MAX)
        self.kit.servo[TILT_CH].angle = self.tilt

    def release_pan(self):
        if self.pan_live:
            self.kit.servo[PAN_CH].angle = None
            self.pan_live = False

    def release_pan_if_idle(self):
        if self.pan_live and time.time() - self.last_pan_move > PAN_IDLE_RELEASE:
            self.release_pan()

    def step_towards(self, pan_t, tilt_t, dt, pan_speed=PAN_SPEED, tilt_speed=TILT_SPEED):
        """Move toward the target angles at a limited speed (non-blocking)."""
        pan_t = clamp(pan_t, PAN_MIN, PAN_MAX)
        tilt_t = clamp(tilt_t, TILT_MIN, TILT_MAX)
        dp = pan_t - self.pan
        if (self.pan_live and abs(dp) > 0.05) or (not self.pan_live and abs(dp) > 0.5):
            self.write_pan(self.pan + clamp(dp, -pan_speed * dt, pan_speed * dt))
        dtl = tilt_t - self.tilt
        if abs(dtl) > 0.05:
            self.write_tilt(self.tilt + clamp(dtl, -tilt_speed * dt, tilt_speed * dt))

    @property
    def firing(self):
        return self.relay.value == 1

    def fire(self, seconds):
        """Start firing, or keep firing for `seconds` more (capped at MAX_CONTINUOUS_FIRE)."""
        now = time.time()
        if not self.firing:
            self.fire_started = now
            self.relay.on()
            log("FIRE")
        self.firing_until = min(max(self.firing_until, now + seconds), self.fire_started + MAX_CONTINUOUS_FIRE)

    def stop_fire(self):
        if self.firing:
            self.relay.off()
        self.firing_until = 0.0

    def update_relay(self):
        if self.firing and time.time() >= self.firing_until:
            self.relay.off()

    def shutdown(self):
        with self.lock:
            self.relay.off()
            self.write_pan(PAN_CENTER)
            self.write_tilt(TILT_CENTER)
            time.sleep(0.5)
            self.release_pan()
            self.relay.close()
        # keep the relay OFF after the program exits
        subprocess.run(["pinctrl", "set", str(RELAY_PIN), "op", "dh" if RELAY_ACTIVE_LOW else "dl"])


# ------------------------------ calibration ------------------------------
class Calibration:
    """Maps a pixel (x, y) in the camera picture to (pan, tilt) servo angles and back."""

    def __init__(self):
        self.points = []
        self.coef = None
        try:
            with open(CALIB_FILE) as f:
                self.points = json.load(f)
        except (OSError, ValueError):
            self.points = []
        self.fit()

    def fit(self):
        self.coef = None
        if len(self.points) >= 3:
            A = np.array([[1.0, p["x"], p["y"]] for p in self.points])
            cp = np.linalg.lstsq(A, np.array([p["pan"] for p in self.points]), rcond=None)[0]
            ct = np.linalg.lstsq(A, np.array([p["tilt"] for p in self.points]), rcond=None)[0]
            self.coef = (cp, ct)

    def save(self):
        with open(CALIB_FILE, "w") as f:
            json.dump(self.points, f, indent=1)

    def add(self, x, y, pan, tilt):
        self.points.append({"x": round(x, 1), "y": round(y, 1), "pan": round(pan, 1), "tilt": round(tilt, 1)})
        self.fit()
        self.save()

    def clear(self):
        self.points = []
        self.fit()
        self.save()

    def _linear(self):
        """(a0, a1, a2), (b0, b1, b2) with pan = a0 + a1*x + a2*y, tilt = b0 + b1*x + b2*y."""
        if self.coef is not None:
            return self.coef
        # rough guess from the lens field of view until calibrated:
        # left in picture -> bigger pan (left), higher in picture -> bigger tilt (up)
        a = np.array([PAN_CENTER + FRAME_W / 2 * HFOV / FRAME_W, -HFOV / FRAME_W, 0.0])
        b = np.array([TILT_CENTER + FRAME_H / 2 * VFOV / FRAME_H, 0.0, -VFOV / FRAME_H])
        return a, b

    def to_angles(self, x, y):
        a, b = self._linear()
        v = np.array([1.0, x, y])
        return float(a @ v), float(b @ v)

    def to_pixel(self, pan, tilt):
        """Where in the picture the gun is pointing (None if the map can't be inverted)."""
        a, b = self._linear()
        m = np.array([[a[1], a[2]], [b[1], b[2]]])
        if abs(np.linalg.det(m)) < 1e-9:
            return None
        x, y = np.linalg.solve(m, np.array([pan - a[0], tilt - b[0]]))
        return float(x), float(y)


# ------------------------------ camera + detector ------------------------------
def make_camera():
    from libcamera import Transform, controls
    from picamera2 import Picamera2

    cam = Picamera2()
    cfg = cam.create_video_configuration(main={"size": (FRAME_W, FRAME_H), "format": "RGB888"},
                                         transform=Transform(hflip=HFLIP, vflip=VFLIP))
    cam.configure(cfg)
    cam.start()
    try:
        cam.set_controls({"AfMode": controls.AfModeEnum.Continuous})   # autofocus
    except Exception as e:
        log(f"autofocus not available: {e}")
    time.sleep(1)
    return cam


class Detector:
    def __init__(self):
        from ultralytics import YOLO

        path = MODEL_PATH if os.path.isdir(MODEL_PATH) else "yolo11n.pt"
        if path != MODEL_PATH:
            log(f"{MODEL_PATH} not found - using yolo11n.pt (slower). Run the NCNN export step.")
        self.model = YOLO(path, task="detect")
        self.names = self.model.names

    def detect(self, frame):
        """Returns a list of (class_id, confidence, (x1, y1, x2, y2))."""
        r = self.model.predict(frame, imgsz=IMGSZ, conf=CONF, verbose=False)[0]
        out = []
        if r.boxes is None or len(r.boxes) == 0:
            return out
        xyxy = r.boxes.xyxy.cpu().numpy()
        cls = r.boxes.cls.cpu().numpy().astype(int)
        conf = r.boxes.conf.cpu().numpy()
        for (x1, y1, x2, y2), c, p in zip(xyxy, cls, conf):
            out.append((int(c), float(p), (int(x1), int(y1), int(x2), int(y2))))
        return out


# ------------------------------ turret logic ------------------------------
class Turret:
    def __init__(self, hw, calib):
        self.hw = hw
        self.calib = calib
        self.mode = START_MODE
        self.level = "standby"       # auto setting (see AUTO_LEVELS) - always starts in standby
        self.hits = 0
        self.last_seen = 0.0
        self.target = None           # smoothed (x, y) of the bottle in the picture
        self.bottle_now = None       # (x, y) of the bottle in the current frame, or None
        self.engaged = False
        self.aim_since = None
        self.last_fire = -1e9
        self.person = False
        self.status = "starting"
        self.fps = 0.0
        self.manual_target = None        # (pan, tilt) the mouse is asking for in Manual
        self.fire_session = False        # manual FIRE button currently held
        self.fire_needs_release = False  # hit the max squirt length - must let go first
        self.names = {}                  # class id -> name, filled in from the detector
        self.target_class = TARGET_CLASS
        try:
            with open(SETTINGS_FILE) as f:
                cid = int(json.load(f)["target"])
            if cid != PERSON_CLASS:
                self.target_class = cid
        except (OSError, ValueError, KeyError, TypeError):
            pass

    @property
    def target_name(self):
        return self.names.get(self.target_class, str(self.target_class))

    def set_target(self, cid):
        if cid == PERSON_CLASS:
            return "people can't be targets"
        if self.names and cid not in self.names:
            return "unknown object"
        self.target_class = cid
        self.engaged = False
        self.target = None
        self.aim_since = None
        self.hits = 0
        self.hw.stop_fire()
        try:
            with open(SETTINGS_FILE, "w") as f:
                json.dump({"target": cid}, f)
        except OSError:
            pass
        log(f"target -> {self.target_name}")
        return "ok"

    def set_mode(self, mode):
        if mode in MODES and mode != self.mode:
            self.mode = mode
            self.level = "standby"
            self.engaged = False
            self.aim_since = None
            self.target = None
            self.manual_target = None
            self.hw.stop_fire()
            log(f"mode -> {mode}")

    def set_level(self, level):
        if level not in AUTO_LEVELS or self.mode != "auto":
            return
        self.level = level
        if level != "fire":
            self.hw.stop_fire()
        if level == "standby":
            self.engaged = False
            self.target = None
            self.aim_since = None
        log(f"auto -> {level}")

    def aim_at_pixel(self, x, y):
        """Manual: point the gun at this spot in the camera picture (via the aim map)."""
        pan, tilt = self.calib.to_angles(clamp(x, 0, FRAME_W), clamp(y, 0, FRAME_H))
        self.manual_target = (clamp(pan, PAN_MIN, PAN_MAX), clamp(tilt, TILT_MIN, TILT_MAX))

    def nudge(self, dpan, dtilt):
        """Manual: fine-tune the aim by a small step from where it is heading."""
        pan, tilt = self.manual_target or (self.hw.pan, self.hw.tilt)
        self.manual_target = (clamp(pan + dpan * MANUAL_NUDGE, PAN_MIN, PAN_MAX),
                              clamp(tilt + dtilt * MANUAL_NUDGE, TILT_MIN, TILT_MAX))

    def manual_fire(self):
        """Called repeatedly while the FIRE button is held."""
        if self.mode != "manual":
            return "switch to Manual to fire by hand"
        if self.person:
            self.hw.stop_fire()
            return "blocked - a person is in view"
        hw = self.hw
        capped = (self.fire_session and not hw.firing
                  and time.time() - hw.fire_started >= MAX_CONTINUOUS_FIRE - 0.05)
        if self.fire_needs_release or capped:
            self.fire_needs_release = True
            return f"max squirt is {MAX_CONTINUOUS_FIRE:g} s - let go of fire and press again"
        hw.fire(MANUAL_FIRE_HOLD)
        self.fire_session = True
        return "ok"

    def manual_release(self):
        """FIRE button let go."""
        self.fire_session = False
        self.fire_needs_release = False
        self.hw.stop_fire()

    def update(self, dets, dt):
        hw = self.hw
        now = time.time()
        hw.update_relay()

        bottles = [d for d in dets if d[0] == self.target_class]   # (any chosen target, not just bottles)
        self.person = any(d[0] == PERSON_CLASS for d in dets)
        if self.person:
            hw.stop_fire()

        if bottles:
            _, _, (x1, y1, x2, y2) = max(bottles, key=lambda d: d[1])
            c = np.array([(x1 + x2) / 2.0, (y1 + y2) / 2.0])
            self.bottle_now = (float(c[0]), float(c[1]))
            self.target = c if self.target is None else (1 - SMOOTHING) * self.target + SMOOTHING * c
            self.hits += 1
            self.last_seen = now
        else:
            self.bottle_now = None
            self.hits = 0

        if self.mode == "manual":
            if self.manual_target is not None:
                hw.step_towards(*self.manual_target, dt, MANUAL_PAN_SPEED, MANUAL_TILT_SPEED)
            hw.release_pan_if_idle()
            if self.person:
                self.status = "Person in view - firing blocked"
            elif hw.firing:
                self.status = "Firing"
            else:
                self.status = "Manual control"
            return

        # ---------------- auto ----------------
        name = self.target_name
        if self.level == "standby":          # rest in the middle; keep detecting but ignore the target
            hw.stop_fire()
            self.engaged = False
            hw.step_towards(PAN_CENTER, TILT_CENTER, dt)
            if abs(hw.pan - PAN_CENTER) < 0.1:
                hw.release_pan_if_idle()
            self.status = "standby · not tracking"
            return
        if not self.engaged and self.hits >= CONFIRM_FRAMES:
            self.engaged = True
            log(f"{name} confirmed, aiming")
        if self.engaged and now - self.last_seen > LOST_SECONDS:
            self.engaged = False
            self.target = None
            self.aim_since = None
            log(f"{name} lost, returning to centre")

        if not self.engaged:
            hw.step_towards(PAN_CENTER, TILT_CENTER, dt)
            if abs(hw.pan - PAN_CENTER) < 0.1:
                hw.release_pan_if_idle()
            self.status = (f"spotted · confirming {self.hits}/{CONFIRM_FRAMES}" if bottles
                           else "searching for")
            return

        pan_t, tilt_t = self.calib.to_angles(*self.target)
        reachable = PAN_MIN - 1 <= pan_t <= PAN_MAX + 1 and TILT_MIN - 1 <= tilt_t <= TILT_MAX + 1
        pan_c, tilt_c = clamp(pan_t, PAN_MIN, PAN_MAX), clamp(tilt_t, TILT_MIN, TILT_MAX)
        hw.step_towards(pan_c, tilt_c, dt)
        if abs(hw.pan - pan_c) < 0.1:
            hw.release_pan_if_idle()

        on_aim = abs(hw.pan - pan_c) < AIM_TOLERANCE and abs(hw.tilt - tilt_c) < AIM_TOLERANCE
        self.aim_since = (self.aim_since or now) if on_aim else None
        settled = on_aim and now - self.aim_since >= SETTLE_SECONDS
        cooled = now - self.last_fire >= FIRE_SECONDS + COOLDOWN_SECONDS

        if self.person:
            self.status = "person in view · holding fire"
        elif not reachable:
            self.status = "out of reach"
        elif hw.firing:
            self.status = "firing at"
        elif not settled:
            self.status = "aiming at"
        elif self.level != "fire":
            self.status = "locked on · not firing"
        elif not cooled:
            self.status = "on target · cooling down"
        elif self.bottle_now is None:
            self.status = "on target · waiting to see it"
        else:
            hw.fire(FIRE_SECONDS)
            self.last_fire = now
            self.status = "firing at"

    def state(self):
        hw = self.hw
        return {
            "mode": self.mode, "level": self.level, "armed": self.level == "fire", "status": self.status,
            "pan": round(hw.pan, 1), "tilt": round(hw.tilt, 1), "pan_live": hw.pan_live,
            "firing": hw.firing, "person": self.person, "engaged": self.engaged,
            "bottle": None if self.bottle_now is None else [round(v) for v in self.bottle_now],
            "target_id": self.target_class, "target_name": self.target_name,
            "calib_points": len(self.calib.points), "calibrated": self.calib.coef is not None,
            "fps": round(self.fps, 1), "temp": cpu_temp(),
            "limits": {"pan": [PAN_MIN, PAN_MAX], "tilt": [TILT_MIN, TILT_MAX]},
            "frame": [FRAME_W, FRAME_H],
        }


# ------------------------------ drawing on the video ------------------------------
FONT = cv2.FONT_HERSHEY_SIMPLEX


INK = (56, 27, 37)                 # #251b38, the site's ink colour (BGR)


def label(img, text, x, y, bg, fg=INK, scale=0.7):
    (w, h), base = cv2.getTextSize(text, FONT, scale, 2)
    y = max(h + 10, y)
    cv2.rectangle(img, (x, y - h - 10), (x + w + 12, y + base - 2), bg, -1)
    cv2.putText(img, text, (x + 6, y - 5), FONT, scale, fg, 2, cv2.LINE_AA)


def draw(frame, dets, names, turret):
    img = frame.copy()
    for c, p, (x1, y1, x2, y2) in dets:
        if c == turret.target_class:
            col, tag = (255, 77, 124), (255, 204, 223)      # violet box, purple tag
        elif c == PERSON_CLASS:
            col, tag = (94, 36, 224), (237, 217, 247)       # red-pink box, pink tag
        else:
            col, tag = (230, 206, 216), (230, 206, 216)     # lavender
        cv2.rectangle(img, (x1, y1), (x2, y2), col, 3)
        label(img, f"{names.get(c, c)} {p:.0%}", x1, y1, tag)

    # small centre mark of the camera
    cx, cy = FRAME_W // 2, FRAME_H // 2
    cv2.line(img, (cx - 8, cy), (cx + 8, cy), (230, 230, 230), 1)
    cv2.line(img, (cx, cy - 8), (cx, cy + 8), (230, 230, 230), 1)

    # where the gun is pointing (from the calibration map)
    hw = turret.hw
    gp = turret.calib.to_pixel(hw.pan, hw.tilt)
    if gp is not None:
        gx, gy = int(gp[0]), int(gp[1])
        if -40 < gx < FRAME_W + 40 and -40 < gy < FRAME_H + 40:
            col = (94, 36, 224) if hw.firing else (32, 176, 255)   # red-pink while firing, amber otherwise
            cv2.circle(img, (gx, gy), 22, col, 3)
            for dx, dy in ((1, 0), (-1, 0), (0, 1), (0, -1)):
                cv2.line(img, (gx + dx * 12, gy + dy * 12), (gx + dx * 34, gy + dy * 34), col, 3)
            cv2.circle(img, (gx, gy), 3, col, -1)
    return img


# ------------------------------ web page ------------------------------
PAGE = r"""<!doctype html><html lang="en"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>Rainbringer MK-1</title>
<script>try{var t=localStorage.getItem('rb-theme');if(t)document.documentElement.dataset.theme=t}catch(e){}</script>
<link rel="stylesheet" href="https://fonts.googleapis.com/css2?family=Space+Grotesk:wght@500;700&family=Share+Tech+Mono&family=Press+Start+2P&family=VT323&family=IBM+Plex+Mono:wght@400;600&family=Fredoka:wght@500;600;700&display=swap">
<style>
/* Default theme "portfolio" follows jimmychau.ca: cream / ink / violet, pastel highlighter tags.
   Other themes (picked from the palette button) only change the variables below, plus a few touches at the end. */
:root{--bg:#fffcf8;--ink:#251b38;--muted:#695e79;--accent:#6436ce;--light:#d8cee6;--tagink:#211531;
 --yellow:#ffecac;--pink:#f7d9ed;--peach:#ffe1c4;--mint:#c9efdf;--blue:#d9ddff;--purple:#dfccff;
 --danger:#e0245e;--screen:#1e1630;
 --font:"Segoe UI",Arial,sans-serif;--logofont:var(--font);--case:none;--logols:-.06em;--logosize:36px;
 --chipr:0;--btnr:999px;--btnink:var(--bg);--hintbg:rgba(255,252,248,.92);--hintink:#211531;--vidr:0;--vidborder:none;--bulletr:50%}
:root[data-theme=dark]{--bg:#191127;--ink:#fbf7ff;--muted:#c5b9d8;--accent:#c5a8ff;--light:#4b3b65;--screen:#0f0a19}
:root[data-theme=violet]{--bg:#5124ac;--ink:#fff;--muted:#ede2ff;--accent:#fff1b9;--light:#ad91ed;--screen:#2a1260}
:root[data-theme=storm]{--bg:#0d1b2a;--ink:#e0f2ff;--muted:#86a9c6;--accent:#38bdf8;--light:#1e3a55;--screen:#06101a;--tagink:#e0f2ff;
 --yellow:#4d4112;--pink:#5b1a3a;--peach:#5a3214;--mint:#0f4b4a;--blue:#1d3a6b;--purple:#2e2a6b;--danger:#f43f5e;
 --font:"Space Grotesk","Segoe UI",sans-serif;--case:uppercase;--logols:.06em;--logosize:28px;--chipr:4px;--btnr:6px;
 --btnink:#06101a;--hintbg:rgba(6,16,26,.85);--hintink:#e0f2ff;--vidr:8px;--vidborder:1px solid #1e3a55}
:root[data-theme=fieldops]{--bg:#1f2318;--ink:#e8e4cf;--muted:#a3a386;--accent:#f2a63b;--light:#3a4127;--screen:#12140d;--tagink:#1f2318;
 --yellow:#f2c14e;--pink:#f08a7a;--peach:#e9a86b;--mint:#a9c46c;--blue:#9dbbd0;--purple:#c9bb98;--danger:#e5484d;
 --font:"Share Tech Mono",Consolas,monospace;--case:uppercase;--logols:.04em;--logosize:30px;--chipr:0;--btnr:0;
 --btnink:#1f2318;--hintbg:rgba(18,20,13,.85);--hintink:#e8e4cf;--bulletr:0}
:root[data-theme=arcade]{--bg:#0b0420;--ink:#fff;--muted:#b69cff;--accent:#ff2e88;--light:#3b1d6e;--screen:#000;--tagink:#0b0420;
 --yellow:#facc15;--pink:#ff8cc6;--peach:#fb923c;--mint:#4ade80;--blue:#22d3ee;--purple:#c084fc;--danger:#ff3355;
 --font:"VT323",Consolas,monospace;--logofont:"Press Start 2P",monospace;--case:uppercase;--logols:0;--logosize:18px;
 --chipr:0;--btnr:0;--btnink:#fff;--hintbg:rgba(0,0,0,.8);--hintink:#22d3ee;--vidborder:2px solid #22d3ee;--bulletr:0}
:root[data-theme=blueprint]{--bg:#0f3d6e;--ink:#eaf4ff;--muted:#a9cbee;--accent:#fff;--light:#2d6098;--screen:#0b2f55;--tagink:#0f3d6e;
 --yellow:#fff3b0;--pink:#ffd0dd;--peach:#ffe0c2;--mint:#cdf3e4;--blue:#d6e9ff;--purple:#e4dcff;--danger:#ff5d73;
 --font:"IBM Plex Mono",Consolas,monospace;--case:uppercase;--logols:.08em;--logosize:24px;--chipr:0;--btnr:0;
 --btnink:#0f3d6e;--hintbg:rgba(11,47,85,.88);--hintink:#eaf4ff;--vidborder:1.5px dashed #a9cbee;--bulletr:0}
:root[data-theme=toy]{--bg:#fff6d6;--ink:#1d3557;--muted:#5c6f8a;--accent:#ff6b35;--light:#f1dc9c;--screen:#1d3557;--tagink:#1d3557;
 --yellow:#ffd166;--pink:#ffb3c1;--peach:#ffc49b;--mint:#8ee3d8;--blue:#a9d6ff;--purple:#cdb4ff;--danger:#e63946;
 --font:"Fredoka","Segoe UI",sans-serif;--logols:-.02em;--logosize:34px;--chipr:999px;--btnr:999px;--btnink:#fff;
 --hintbg:rgba(255,246,214,.94);--hintink:#1d3557;--vidr:18px;--vidborder:3px solid #1d3557}
*{box-sizing:border-box}
html{background:var(--bg)}
body{margin:0;background:var(--bg);color:var(--ink);font:15px/1.55 var(--font)}
::selection{background:var(--purple);color:var(--tagink)}

/* ---- header ---- */
header{display:flex;align-items:center;gap:22px;padding:18px 28px 12px;flex-wrap:wrap;margin:0 auto;
 width:min(100%,max(616px,calc((100vh - 250px) * 16 / 9 + 56px)))}
.logo{display:inline-block;font-family:var(--logofont);font-size:var(--logosize);font-weight:800;white-space:nowrap;
 letter-spacing:var(--logols);text-transform:var(--case);line-height:1;text-shadow:1.5px 1.5px 0 var(--light)}
.logo .mk{color:var(--accent);font-weight:600;margin-left:.18em}
.modes{display:flex;gap:20px;font-size:19px;text-transform:var(--case)}
.modes button{position:relative;border:0;background:none;color:var(--muted);font:inherit;font-weight:500;padding:4px 0;cursor:pointer;text-transform:inherit}
.modes button:hover{color:var(--ink)}
.modes button.on{color:var(--ink);font-weight:700}
.scribble{position:absolute;left:-4%;width:108%;height:8px;bottom:-4px;fill:none;stroke:var(--accent);stroke-width:2.2;
 stroke-linecap:round;overflow:visible;opacity:0;transition:opacity .2s}
.modes button.on .scribble{opacity:1}
.spacer{flex:1}
.pills{display:flex;gap:8px;flex-wrap:wrap;align-items:center}
.pill{display:inline-flex;align-items:center;padding:2px 7px 3px;font-size:13.5px;color:var(--muted);white-space:nowrap;
 border-radius:var(--chipr);box-shadow:inset 0 0 0 1.5px var(--light)}
.pill .dot{display:none}
.pill.ok{background:var(--mint);color:var(--tagink);box-shadow:none}
.pill.warn{background:var(--yellow);color:var(--tagink);box-shadow:none}
.pill.bad{background:var(--pink);color:var(--tagink);box-shadow:inset 0 0 0 2px var(--danger);font-weight:700}
.themepick{position:relative}
.round{width:40px;height:40px;border-radius:50%;border:0;display:grid;place-items:center;cursor:pointer;background:var(--accent);color:var(--btnink);padding:0}
.round:hover{filter:brightness(1.08)}
.round svg{width:22px;height:22px;fill:none;stroke:currentColor;stroke-width:1.8;stroke-linecap:round;stroke-linejoin:round}
.menu{position:absolute;right:0;top:calc(100% + 8px);z-index:20;min-width:220px;background:var(--bg);color:var(--ink);
 border:1.5px solid var(--light);padding:6px;display:flex;flex-direction:column;box-shadow:0 12px 30px rgba(0,0,0,.22)}
.menu .mt{font-size:12px;color:var(--muted);padding:4px 8px 6px;text-transform:var(--case)}
.menu button{display:flex;align-items:center;gap:10px;width:100%;border:0;background:none;color:var(--ink);font-size:15px;
 padding:7px 8px;cursor:pointer;text-align:left}
.menu button:hover,.menu button:focus-visible{background:var(--light);outline:none}
.menu button[aria-checked=true]{font-weight:700}
.menu button[aria-checked=true]::after{content:"\2713";margin-left:auto;color:var(--accent)}
.menu .sw{display:flex;flex:none}
.menu .sw i{width:13px;height:13px;border-radius:50%;margin-right:-4px;box-shadow:0 0 0 1.5px var(--bg),inset 0 0 0 1px rgba(128,128,128,.45)}

/* ---- stage: video + control strip, sized so both fit on screen ---- */
main{padding:4px 28px 36px}
.stage{width:min(100%,max(560px,calc((100vh - 250px) * 16 / 9)));margin:0 auto}
.video{position:relative;background:var(--screen);overflow:hidden;user-select:none;border-radius:var(--vidr);border:var(--vidborder)}
.brk{display:none;position:absolute;width:24px;height:24px;pointer-events:none;border:0 solid var(--accent);z-index:2}
.brk.tl{left:10px;top:10px;border-left-width:3px;border-top-width:3px}
.brk.tr{right:10px;top:10px;border-right-width:3px;border-top-width:3px}
.brk.bl{left:10px;bottom:10px;border-left-width:3px;border-bottom-width:3px}
.brk.br{right:10px;bottom:10px;border-right-width:3px;border-bottom-width:3px}
.video img{display:block;width:100%;aspect-ratio:16/9;object-fit:contain;-webkit-user-drag:none}
.video.manual{cursor:crosshair}
.video.manual.locked{cursor:not-allowed}
.banner{position:absolute;left:14px;top:14px;padding:2px 8px 3px;font-weight:700;font-size:14px;pointer-events:none;
 background:var(--yellow);color:var(--tagink);border-radius:var(--chipr);z-index:3}
.banner.fire{background:var(--danger);color:#fff}
.banner.block{background:var(--peach);box-shadow:inset 0 0 0 2px var(--danger)}
.banner.lock{background:var(--blue)}
.banner.armed{background:var(--pink)}
.hintbar{position:absolute;left:50%;bottom:14px;transform:translateX(-50%);padding:2px 9px 3px;font-size:13px;
 background:var(--hintbg);color:var(--hintink);pointer-events:none;white-space:nowrap;border-radius:var(--chipr);z-index:3}

.strip{display:grid;grid-template-columns:minmax(150px,230px) 1fr auto;gap:14px 28px;align-items:center;
 padding:14px 0 16px;border-bottom:1.5px solid var(--light)}
.field label{display:block;font-size:12.5px;color:var(--muted);margin-bottom:1px}
select{width:100%;background:var(--bg);color:var(--ink);border:0;border-bottom:2px solid var(--accent);border-radius:0;
 padding:3px 2px 4px;font:inherit;font-size:17px;font-weight:600;cursor:pointer}
select:focus{outline:2px solid var(--accent);outline-offset:2px}
.readouts{display:flex;flex-wrap:wrap;gap:4px 22px;font-size:14.5px;align-items:center}
.readouts>span{color:var(--muted);white-space:nowrap} .readouts>span::before{content:"> "}
.readouts b{color:var(--ink);font-weight:600;font-variant-numeric:tabular-nums;margin-left:5px}
/* in auto the target label says what the turret is doing: "searching for" [bird] */
.field label.say{display:inline-block;padding:1px 7px 2px;margin-bottom:5px;font-size:13.5px;font-weight:600;color:var(--tagink);
 background:var(--yellow);border-radius:var(--chipr)}
.field label.say.idle{background:none;color:var(--muted);box-shadow:inset 0 0 0 1.5px var(--light)}
.field label.say.aim{background:var(--blue)} .field label.say.on{background:var(--mint)}
.field label.say.fire{background:var(--danger);color:#fff} .field label.say.block{background:var(--peach);box-shadow:inset 0 0 0 1.5px var(--danger)}
.actions{display:flex;gap:8px;align-items:center;justify-content:flex-end;flex-wrap:wrap}
button.btn{border:0;border-radius:var(--btnr);padding:8px 16px;font:inherit;font-size:14px;font-weight:600;cursor:pointer;user-select:none;
 background:var(--accent);color:var(--btnink);transition:transform .08s,filter .15s;white-space:nowrap}
button.btn:hover{filter:brightness(1.08)} button.btn:active{transform:scale(.96)}
button.btn.ghost{background:none;color:var(--ink);box-shadow:inset 0 0 0 1.5px var(--accent)}
button.btn.ghost:hover{background:var(--light);filter:none}
button.btn.on{background:var(--ink);color:var(--bg)}
/* auto mode: three option cards (standby / lock on / lock on + fire), each with an icon and a one-line hint */
.strip.auto{grid-template-columns:minmax(150px,230px) minmax(0,1fr);align-items:end}
.strip.auto .readouts{grid-column:1/-1;order:3;font-size:13.5px}
#c_auto{display:block}
.mlabel{display:block;font-size:12.5px;color:var(--muted);margin-bottom:5px}
.mlabel b{color:var(--ink);font-weight:600}
.levels{display:grid;grid-template-columns:repeat(3,minmax(0,1fr));border:2px solid var(--ink);border-radius:var(--vidr);overflow:hidden}
.levels button{display:flex;align-items:center;gap:10px;border:0;background:none;color:var(--ink);font:inherit;text-align:left;
 padding:8px 12px;cursor:pointer;min-width:0}
.levels button+button{border-left:2px solid var(--ink)}
.levels button:hover{background:var(--light)}
.levels svg{flex:none;width:22px;height:22px;fill:none;stroke:currentColor;stroke-width:2;stroke-linecap:round;stroke-linejoin:round}
.levels .t{display:flex;flex-direction:column;min-width:0;line-height:1.25}
.levels b{font-size:15px;font-weight:700;text-transform:var(--case)}
.levels small{font-size:12px;color:var(--muted)}
.levels button[aria-checked=true] small{color:inherit;opacity:.85}
.levels button[data-l=standby][aria-checked=true]{background:var(--light)}
.levels button[data-l=lock][aria-checked=true]{background:var(--blue);color:var(--tagink)}
.levels button[data-l=fire][aria-checked=true]{background:var(--danger);color:#fff}
.levels button:focus-visible{outline:2px solid var(--accent);outline-offset:-4px}
.note{color:var(--muted);font-size:13px;margin:8px 0 0}

/* ---- fold-away sections ---- */
.more{display:grid;grid-template-columns:1fr 1fr;gap:0 40px}
details{border-bottom:1.5px solid var(--light)}
summary{list-style:none;display:flex;align-items:center;gap:9px;padding:12px 0;font-size:17px;font-weight:700;
 letter-spacing:-.02em;cursor:pointer;user-select:none;text-transform:var(--case)}
summary::-webkit-details-marker{display:none}
summary::before{content:"";width:11px;height:11px;border-radius:var(--bulletr);background:var(--ink);flex:none}
summary small{text-transform:none}
summary::after{content:"";margin-left:auto;width:8px;height:8px;border-right:2px solid var(--muted);border-bottom:2px solid var(--muted);
 transform:rotate(-45deg);transition:transform .2s}
details[open] summary::after{transform:rotate(45deg)}
summary small{font-weight:400;font-size:13px;color:var(--muted);letter-spacing:0}
.body{padding:0 0 16px}
.howto{display:grid;grid-template-columns:auto 1fr;gap:7px 12px;align-items:center;font-size:14.5px}
.howto .k{justify-self:start;padding:1px 7px 2px;font-size:13px;font-weight:600;background:var(--purple);color:var(--tagink);border-radius:var(--chipr)}
.howto .k.fire{background:var(--pink);box-shadow:inset 0 0 0 1.5px var(--danger)}
.howto .k.mouse{background:var(--blue)}
.hint{color:var(--muted);font-size:13.5px;margin:0 0 12px}
.row{display:flex;gap:8px;flex-wrap:wrap;align-items:center}
button:focus-visible,summary:focus-visible{outline:2px solid var(--accent);outline-offset:3px}
.hidden{display:none!important}
#toast{position:fixed;left:50%;bottom:24px;transform:translateX(-50%);background:var(--ink);color:var(--bg);
 padding:8px 14px;opacity:0;transition:opacity .2s;pointer-events:none;z-index:9;font-weight:600;border-radius:var(--chipr)}
#toast.show{opacity:1}

/* ---- per-theme touches ---- */
:root[data-theme]:not([data-theme=dark]):not([data-theme=violet]) .modes button.on .scribble{display:none}
:root[data-theme=storm] body{background-image:repeating-linear-gradient(105deg,transparent 0 26px,rgba(125,211,252,.05) 26px 27px)}
:root[data-theme=storm] .modes button.on,:root[data-theme=blueprint] .modes button.on{box-shadow:inset 0 -2px 0 var(--accent)}
:root[data-theme=fieldops] .modes button.on,:root[data-theme=arcade] .modes button.on{color:var(--accent);box-shadow:inset 0 0 0 1.5px var(--accent);padding:2px 10px}
:root[data-theme=fieldops] .brk{display:block}
:root[data-theme=fieldops] .banner{left:22px;top:22px}
:root[data-theme=fieldops] .logo,:root[data-theme=blueprint] .logo{font-weight:600}
:root[data-theme=arcade] body{font-size-adjust:.62}
:root[data-theme=arcade] .logo{font-size-adjust:none;font-weight:400;text-shadow:2px 2px 0 var(--accent)}
:root[data-theme=arcade] .video::after{content:"";position:absolute;inset:0;pointer-events:none;z-index:2;
 background:repeating-linear-gradient(0deg,rgba(255,255,255,.05) 0 1px,transparent 1px 3px)}
:root[data-theme=blueprint] body{background-image:linear-gradient(rgba(255,255,255,.06) 1px,transparent 1px),
 linear-gradient(90deg,rgba(255,255,255,.06) 1px,transparent 1px);background-size:24px 24px}
:root[data-theme=blueprint] .strip,:root[data-theme=blueprint] details{border-bottom-style:dashed}
:root[data-theme=toy] .modes button.on{background:var(--accent);color:#fff;padding:2px 14px;border-radius:999px}
:root[data-theme=toy] button.btn{box-shadow:inset 0 0 0 2px var(--ink)}
:root[data-theme=toy] .pill{padding:2px 10px 3px}
:root[data-theme=toy] .logo{font-weight:700}

@media (max-width:860px){.strip{grid-template-columns:1fr auto}.readouts{grid-column:1/-1;order:3}.more{grid-template-columns:1fr}
 .strip.auto{grid-template-columns:1fr}.strip.auto .field{max-width:320px}}
@media (max-width:600px){header{padding:14px 16px 8px;gap:14px;width:100%}.logo{font-size:calc(var(--logosize) * .85)}main{padding:4px 16px 24px}
 .stage{width:100%}.strip{grid-template-columns:1fr}.actions{justify-content:flex-start}.strip.auto{grid-template-columns:1fr}
 .levels button{flex-direction:column;align-items:center;text-align:center;gap:4px;padding:8px 4px}.levels .t{align-items:center}
 .hintbar{display:none}}
</style></head><body>
<header>
 <div class="logo">rainbringer<span class="mk">mk-1</span></div>
 <nav class="modes" aria-label="Mode">
  <button id="m_manual" onclick="setMode('manual')">manual<svg class="scribble" viewBox="0 0 100 6" preserveAspectRatio="none" aria-hidden="true"><path d="M2 3 L24 2 Q40 5 66 2 L98 3"/></svg></button>
  <button id="m_auto" onclick="setMode('auto')">auto<svg class="scribble" viewBox="0 0 100 6" preserveAspectRatio="none" aria-hidden="true"><path d="M2 3 L24 2 Q40 5 66 2 L98 3"/></svg></button>
 </nav>
 <div class="spacer"></div>
 <div class="pills">
  <span class="pill" id="p_conn"><span class="dot"></span><span>connecting</span></span>
  <span class="pill" id="p_target"><span class="dot"></span><span>target</span></span>
  <span class="pill" id="p_person"><span class="dot"></span><span>person</span></span>
  <span class="pill" id="p_fps"><span class="dot"></span><span>fps</span></span>
  <span class="pill" id="p_temp"><span class="dot"></span><span>temp</span></span>
 </div>
 <div class="themepick">
  <button class="round" id="themebtn" title="theme" aria-label="Choose theme" aria-haspopup="menu" aria-expanded="false" aria-controls="thememenu">
   <svg viewBox="0 0 24 24"><path d="M12 3a9 9 0 0 0 0 18c1.2 0 1.7-.8 1.7-1.6 0-.5-.2-.8-.4-1.1-.3-.3-.4-.7-.4-1.1 0-.9.7-1.6 1.6-1.6H16a5 5 0 0 0 5-5C21 6.6 17 3 12 3z"/><circle cx="7.5" cy="11.5" r="1.1"/><circle cx="10.5" cy="7.5" r="1.1"/><circle cx="15.5" cy="8" r="1.1"/></svg>
  </button>
  <div class="menu hidden" id="thememenu" role="menu" aria-label="Theme">
   <div class="mt">theme</div>
   <button role="menuitemradio" data-t="" style="font-family:'Segoe UI',Arial,sans-serif"><span class="sw"><i style="background:#fffcf8"></i><i style="background:#6436ce"></i><i style="background:#ffecac"></i></span>portfolio</button>
   <button role="menuitemradio" data-t="dark" style="font-family:'Segoe UI',Arial,sans-serif"><span class="sw"><i style="background:#191127"></i><i style="background:#c5a8ff"></i><i style="background:#c9efdf"></i></span>portfolio &middot; dark</button>
   <button role="menuitemradio" data-t="violet" style="font-family:'Segoe UI',Arial,sans-serif"><span class="sw"><i style="background:#5124ac"></i><i style="background:#fff1b9"></i><i style="background:#ad91ed"></i></span>portfolio &middot; violet</button>
   <button role="menuitemradio" data-t="storm" style="font-family:'Space Grotesk',sans-serif"><span class="sw"><i style="background:#0d1b2a"></i><i style="background:#38bdf8"></i><i style="background:#0f4b4a"></i></span>storm</button>
   <button role="menuitemradio" data-t="fieldops" style="font-family:'Share Tech Mono',monospace"><span class="sw"><i style="background:#1f2318"></i><i style="background:#f2a63b"></i><i style="background:#a9c46c"></i></span>field ops</button>
   <button role="menuitemradio" data-t="arcade" style="font-family:'VT323',monospace;font-size:20px"><span class="sw"><i style="background:#0b0420"></i><i style="background:#ff2e88"></i><i style="background:#22d3ee"></i></span>arcade</button>
   <button role="menuitemradio" data-t="blueprint" style="font-family:'IBM Plex Mono',monospace"><span class="sw"><i style="background:#0f3d6e"></i><i style="background:#ffffff"></i><i style="background:#a9cbee"></i></span>blueprint</button>
   <button role="menuitemradio" data-t="toy" style="font-family:'Fredoka',sans-serif"><span class="sw"><i style="background:#fff6d6"></i><i style="background:#ff6b35"></i><i style="background:#2ec4b6"></i></span>water toy</button>
  </div>
 </div>
</header>
<main>
 <div class="stage">
  <div class="video" id="video">
   <img id="cam" src="/stream" alt="camera" draggable="false">
   <span class="brk tl"></span><span class="brk tr"></span><span class="brk bl"></span><span class="brk br"></span>
   <div class="banner" id="banner">manual</div>
   <div class="hintbar" id="hintbar">move the mouse to aim &middot; hold right-click to fire &middot; left-click to lock</div>
  </div>

  <div class="strip" id="strip">
   <div class="field">
    <label for="target" id="tlabel">target</label>
    <select id="target" onchange="cmd('a=target&v='+this.value)"></select>
   </div>
   <div class="readouts">
    <span>pan<b id="v_pan">-</b></span><span>tilt<b id="v_tilt">-</b></span>
    <span id="r_lock">aim<b id="v_lock">-</b></span><span>aim map<b id="v_cal">-</b></span>
   </div>
   <div class="actions" id="c_manual">
    <button class="btn" id="lockbtn" onclick="toggleLock()">lock aim</button>
    <button class="btn ghost" onclick="cmd('a=center')">centre</button>
   </div>
   <div class="hidden" id="c_auto">
    <span class="mlabel" id="lvlabel">auto mode &middot; <b id="lvname">standby</b></span>
    <div class="levels" id="levels" role="radiogroup" aria-labelledby="lvlabel">
     <button role="radio" data-l="standby" aria-checked="true" onclick="cmd('a=level&v=standby')">
      <svg viewBox="0 0 24 24" aria-hidden="true"><circle cx="12" cy="12" r="9"/><path d="M10 9v6M14 9v6"/></svg>
      <span class="t"><b>standby</b><small>stays centred, ignores target</small></span></button>
     <button role="radio" data-l="lock" aria-checked="false" onclick="cmd('a=level&v=lock')">
      <svg viewBox="0 0 24 24" aria-hidden="true"><circle cx="12" cy="12" r="7"/><path d="M12 2v5M12 17v5M2 12h5M17 12h5"/></svg>
      <span class="t"><b>lock on</b><small>follows target, no water</small></span></button>
     <button role="radio" data-l="fire" aria-checked="false" onclick="cmd('a=level&v=fire')">
      <svg viewBox="0 0 24 24" aria-hidden="true"><path d="M12 3s6 6.6 6 11a6 6 0 0 1-12 0c0-4.4 6-11 6-11z"/></svg>
      <span class="t"><b>lock on + fire</b><small>follows and squirts, 5 s gap</small></span></button>
    </div>
   </div>
  </div>
  <p class="note hidden" id="autonote">it never fires while a person is in view &middot; switching to manual always puts auto back on standby</p>

  <div class="more">
   <details id="d_keys">
    <summary>controls <small>mouse &amp; keys</small></summary>
    <div class="body howto">
     <span class="k mouse">mouse on video</span><span>gun points where you point</span>
     <span class="k fire">hold right-click</span><span>fire (max 6 s per press)</span>
     <span class="k">left-click / L</span><span>lock / unlock the aim</span>
     <span class="k">arrow keys</span><span>fine-tune the aim</span>
     <span class="k">space</span><span>also fires &middot; <b>c</b> centres</span>
    </div>
   </details>
   <details id="c_cal">
    <summary>aim calibration <small id="calsum">-</small></summary>
    <div class="body">
     <p class="hint">put the target in view (violet box). move the mouse until the <b>real</b> gun points at it,
      fine-tune with the arrow keys, left-click to lock, then save. do 4&ndash;6 spots spread across the picture.</p>
     <div class="row">
      <button class="btn" onclick="cmd('a=save')">save aim point</button>
      <button class="btn ghost" onclick="if(confirm('Delete all aim points?'))cmd('a=clear')">clear</button>
     </div>
    </div>
   </details>
  </div>
 </div>
</main>
<div id="toast"></div>
<script>
let S={mode:'manual'}, locked=false, pending=null, lastSent='', firing=false, fireTimer=null;
const $=id=>document.getElementById(id);
const video=$('video'), cam=$('cam'), root=document.documentElement;
function toast(t){const e=$('toast');e.textContent=t;e.classList.add('show');clearTimeout(e._t);e._t=setTimeout(()=>e.classList.remove('show'),2500)}
async function cmd(q,quiet){try{const r=await fetch('/cmd?'+q);const t=await r.text();if(t!=='ok'&&!quiet)toast(t);poll();return t}catch(e){toast('turret not reachable')}}
function setMode(m){locked=false;stopFire();cmd('a=mode&v='+m)}
const manual=()=>S.mode==='manual';

// ---- theme picker (remembered per browser) ----
const tbtn=$('themebtn'), tmenu=$('thememenu');
function markTheme(){const cur=root.dataset.theme||'';tmenu.querySelectorAll('[data-t]').forEach(b=>b.setAttribute('aria-checked',String(b.dataset.t===cur)))}
function setTheme(t){if(t)root.dataset.theme=t;else delete root.dataset.theme;try{localStorage.setItem('rb-theme',t)}catch(e){};markTheme()}
function openMenu(open){tmenu.classList.toggle('hidden',!open);tbtn.setAttribute('aria-expanded',String(open));
 if(open){tmenu.style.left='';tmenu.style.right='';const r=tmenu.getBoundingClientRect();   // keep the menu on screen
  if(r.left<8){tmenu.style.left='0';tmenu.style.right='auto'}}
 if(open)(tmenu.querySelector('[aria-checked=true]')||tmenu.querySelector('[data-t]')).focus()}
tbtn.addEventListener('click',e=>{e.stopPropagation();openMenu(tmenu.classList.contains('hidden'))});
tmenu.querySelectorAll('[data-t]').forEach(b=>b.addEventListener('click',()=>{setTheme(b.dataset.t);openMenu(false);tbtn.focus()}));
tmenu.addEventListener('keydown',e=>{const items=[...tmenu.querySelectorAll('[data-t]')],i=items.indexOf(document.activeElement);
 if(e.key==='ArrowDown'){e.preventDefault();items[(i+1)%items.length].focus()}
 else if(e.key==='ArrowUp'){e.preventDefault();items[(i-1+items.length)%items.length].focus()}
 else if(e.key==='Escape'){openMenu(false);tbtn.focus()}
 e.stopPropagation()});
document.addEventListener('click',e=>{if(!tmenu.classList.contains('hidden')&&!e.target.closest('.themepick'))openMenu(false)});
markTheme();

// ---- fold-away sections remember whether they were open ----
['d_keys','c_cal'].forEach(id=>{const d=$(id);
 try{if(localStorage.getItem('rb-open-'+id)==='1')d.open=true}catch(e){}
 d.addEventListener('toggle',()=>{try{localStorage.setItem('rb-open-'+id,d.open?'1':'0')}catch(e){}})});

// ---- mouse aiming ----
function framePos(e){const r=cam.getBoundingClientRect();const fw=(S.frame||[1280,720])[0],fh=(S.frame||[1280,720])[1];
 return [Math.round((e.clientX-r.left)/r.width*fw),Math.round((e.clientY-r.top)/r.height*fh)]}
video.addEventListener('mousemove',e=>{if(manual()&&!locked)pending=framePos(e)});
setInterval(()=>{if(!pending||locked||!manual())return;const k=pending.join(',');pending=null;
 if(k===lastSent)return;lastSent=k;fetch('/cmd?a=aim&x='+k.split(',')[0]+'&y='+k.split(',')[1]).then(r=>r.text()).then(t=>{if(t!=='ok')toast(t)})},50);
function toggleLock(){if(!manual())return;locked=!locked;pending=null;lastSent='';paint()}

// ---- mouse buttons: left = lock, right = fire ----
video.addEventListener('contextmenu',e=>e.preventDefault());
video.addEventListener('pointerdown',e=>{if(!manual())return;
 if(e.button===2){e.preventDefault();startFire()}
 else if(e.button===0){toggleLock()}});
window.addEventListener('pointerup',e=>{if(e.button===2)stopFire()});
function startFire(){if(firing)return;firing=true;paint();
 const go=()=>fetch('/cmd?a=fire').then(r=>r.text()).then(t=>{if(t!=='ok')toast(t)});go();fireTimer=setInterval(go,150)}
function stopFire(){if(!firing)return;firing=false;clearInterval(fireTimer);fetch('/cmd?a=stopfire');paint()}

// ---- keyboard ----
const nudges={ArrowUp:[0,1],w:[0,1],ArrowDown:[0,-1],s:[0,-1],ArrowLeft:[1,0],a:[1,0],ArrowRight:[-1,0],d:[-1,0]};
document.addEventListener('keydown',e=>{if(!manual()||e.target.tagName==='SELECT')return;
 const k=e.key.length===1?e.key.toLowerCase():e.key;
 if(nudges[k]){e.preventDefault();fetch('/cmd?a=move&pan='+nudges[k][0]+'&tilt='+nudges[k][1])}
 else if(k===' '){e.preventDefault();if(!e.repeat)startFire()}
 else if(k==='c'&&!e.repeat){cmd('a=center')}
 else if(k==='l'&&!e.repeat){toggleLock()}});
document.addEventListener('keyup',e=>{if(e.key===' ')stopFire()});
window.addEventListener('blur',stopFire);

// ---- video reconnect ----
cam.onerror=()=>setTimeout(()=>{cam.src='/stream?'+Date.now()},1000);

// ---- status ----
function pill(id,cls,text){const e=$(id);e.className='pill '+cls;e.lastElementChild.textContent=text}
function paint(){
 const m=manual();
 video.classList.toggle('manual',m);video.classList.toggle('locked',m&&locked);
 $('hintbar').classList.toggle('hidden',!m);
 $('hintbar').textContent=locked?'aim locked · left-click or press L to unlock':'move the mouse to aim · hold right-click to fire · left-click to lock';
 $('lockbtn').textContent=locked?'unlock aim':'lock aim';$('lockbtn').classList.toggle('on',locked);
 $('v_lock').textContent=m?(locked?'locked':'following mouse'):'auto';
 const b=$('banner');
 if(S.firing){b.className='banner fire';b.textContent='firing'}
 else if(S.person){b.className='banner block';b.textContent='person in view · no fire'}
 else if(m&&locked){b.className='banner lock';b.textContent='manual · aim locked'}
 else if(!m&&S.level==='fire'){b.className='banner armed';b.textContent='auto · lock on + fire'}
 else if(!m&&S.level==='lock'){b.className='banner lock';b.textContent='auto · lock on'}
 else{b.className='banner';b.textContent=m?'manual':'auto · standby'}
}
async function poll(){
 try{const s=await (await fetch('/state')).json();S=s;const m=s.mode==='manual';
  pill('p_conn','ok','connected');
  $('m_manual').classList.toggle('on',m);$('m_auto').classList.toggle('on',!m);
  $('c_manual').classList.toggle('hidden',!m);$('c_cal').classList.toggle('hidden',!m);$('d_keys').classList.toggle('hidden',!m);
  $('c_auto').classList.toggle('hidden',m);$('autonote').classList.toggle('hidden',m);
  $('strip').classList.toggle('auto',!m);$('r_lock').classList.toggle('hidden',!m);
  if(!m){locked=false;if(firing)stopFire()}
  const tl=$('tlabel'),st=s.status||'';
  if(m){tl.className='';tl.textContent='target'}
  else{tl.textContent=st;tl.className='say'+(/^firing/.test(st)?' fire':/^(person|out of)/.test(st)?' block':/^(on target|locked on)/.test(st)?' on':/^standby/.test(st)?' idle':/^aiming/.test(st)?' aim':'')}
  $('v_pan').textContent=s.pan+'°'+(s.pan_live?'':' (resting)');$('v_tilt').textContent=s.tilt+'°';
  $('v_cal').textContent=s.calibrated?s.calib_points+' points':(s.calib_points+' pts · rough');
  $('calsum').textContent=s.calibrated?s.calib_points+' points saved':'not calibrated yet';
  pill('p_target',s.bottle?'ok':'', (s.bottle?'':'no ')+s.target_name+(s.bottle?' seen':''));
  pill('p_person',s.person?'bad':'', s.person?'person · no fire':'no person');
  pill('p_fps',s.fps>=10?'ok':s.fps>=5?'warn':'bad', s.fps+' fps');
  if(s.temp!==null)pill('p_temp',s.temp<70?'ok':s.temp<80?'warn':'bad',s.temp+' °C');else pill('p_temp','','temp n/a');
  const sel=$('target');if(document.activeElement!==sel&&sel.value!==String(s.target_id))sel.value=String(s.target_id);
  $('levels').querySelectorAll('[data-l]').forEach(b=>{const on=b.dataset.l===s.level;b.setAttribute('aria-checked',String(on));
   if(on)$('lvname').textContent=b.querySelector('b').textContent});
  paint();
 }catch(e){pill('p_conn','bad','offline')}}
fetch('/classes').then(r=>r.json()).then(list=>{const sel=$('target');
 list.forEach(c=>{const o=document.createElement('option');o.value=c.id;o.textContent=c.name;sel.appendChild(o)});
 if(S.target_id!==undefined)sel.value=String(S.target_id)});
setInterval(poll,400);poll();
</script></body></html>"""


class Shared:
    def __init__(self):
        self.jpeg = None
        self.cond = threading.Condition()

    def publish(self, jpg):
        with self.cond:
            self.jpeg = jpg
            self.cond.notify_all()


def make_handler(turret, shared):
    hw = turret.hw

    class Handler(BaseHTTPRequestHandler):
        def log_message(self, *a):
            pass

        def send_text(self, text, ctype="text/plain", code=200):
            data = text.encode()
            self.send_response(code)
            self.send_header("Content-Type", ctype)
            self.send_header("Content-Length", str(len(data)))
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            self.wfile.write(data)

        def do_GET(self):
            u = urlparse(self.path)
            if u.path == "/":
                return self.send_text(PAGE, "text/html; charset=utf-8")
            if u.path == "/state":
                with hw.lock:
                    s = turret.state()
                return self.send_text(json.dumps(s), "application/json")
            if u.path == "/stream":
                return self.stream()
            if u.path == "/classes":
                items = sorted(({"id": int(k), "name": v} for k, v in turret.names.items() if int(k) != PERSON_CLASS),
                               key=lambda d: d["name"])
                return self.send_text(json.dumps(items), "application/json")
            if u.path == "/cmd":
                q = {k: v[0] for k, v in parse_qs(u.query).items()}
                try:
                    return self.send_text(self.run_command(q))
                except (ValueError, KeyError):
                    return self.send_text("bad value")
            self.send_text("not found", code=404)

        def run_command(self, q):  # (not "command" - the web server already uses that name)
            a = q.get("a")
            with hw.lock:
                if a == "mode":
                    if q.get("v") not in MODES:
                        return "unknown mode"
                    turret.set_mode(q["v"])
                elif a == "level":
                    if turret.mode != "auto":
                        return "switch to Auto first"
                    if q.get("v") not in AUTO_LEVELS:
                        return "unknown setting"
                    turret.set_level(q["v"])
                elif a == "aim":
                    if turret.mode != "manual":
                        return "switch to Manual to aim with the mouse"
                    turret.aim_at_pixel(float(q["x"]), float(q["y"]))
                elif a == "move":
                    if turret.mode != "manual":
                        return "switch to Manual to aim by hand"
                    turret.nudge(clamp(float(q.get("pan", 0)), -1, 1), clamp(float(q.get("tilt", 0)), -1, 1))
                elif a == "center":
                    if turret.mode != "manual":
                        return "switch to Manual first"
                    turret.manual_target = (PAN_CENTER, TILT_CENTER)
                elif a == "fire":
                    return turret.manual_fire()
                elif a == "stopfire":
                    turret.manual_release()
                elif a == "save":
                    if turret.mode != "manual":
                        return "switch to Manual first"
                    if turret.bottle_now is None:
                        return f"no {turret.target_name} in view - it needs a violet box first"
                    x, y = turret.bottle_now
                    turret.calib.add(x, y, hw.pan, hw.tilt)
                    log(f"aim point {len(turret.calib.points)}: pixel ({x:.0f},{y:.0f}) -> pan {hw.pan:.1f} tilt {hw.tilt:.1f}")
                elif a == "clear":
                    turret.calib.clear()
                    log("aim points cleared")
                elif a == "target":
                    return turret.set_target(int(q.get("v", "")))
                else:
                    return "unknown command"
            return "ok"

        def stream(self):
            self.send_response(200)
            self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=frame")
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            last = None
            try:
                while True:
                    with shared.cond:
                        shared.cond.wait_for(lambda: shared.jpeg is not None and shared.jpeg is not last, timeout=2)
                        jpg = shared.jpeg
                    if jpg is None or jpg is last:
                        continue
                    last = jpg
                    self.wfile.write(b"--frame\r\nContent-Type: image/jpeg\r\nContent-Length: "
                                     + str(len(jpg)).encode() + b"\r\n\r\n" + jpg + b"\r\n")
            except (BrokenPipeError, ConnectionResetError):
                pass

    return Handler


def local_ip():
    try:
        out = subprocess.run(["hostname", "-I"], capture_output=True, text=True).stdout.split()
        return out[0] if out else "<pi-address>"
    except Exception:
        return "<pi-address>"


# ------------------------------ main ------------------------------
def main():
    hw = Hardware()
    calib = Calibration()
    turret = Turret(hw, calib)
    log("loading detector...")
    det = Detector()
    turret.names = {int(k): v for k, v in det.names.items()}
    if turret.target_class not in turret.names:
        turret.target_class = TARGET_CLASS
    log(f"target: {turret.target_name}")
    cam = make_camera()
    shared = Shared()

    server = ThreadingHTTPServer(("0.0.0.0", PORT), make_handler(turret, shared))
    server.daemon_threads = True
    threading.Thread(target=server.serve_forever, daemon=True).start()
    log(f"control panel: http://{local_ip()}:{PORT}   (Ctrl+C to stop)")

    prev = time.time()
    try:
        while True:
            frame = cam.capture_array()
            dets = det.detect(frame)
            now = time.time()
            dt = min(now - prev, 0.5)
            prev = now
            with hw.lock:
                turret.fps = 0.9 * turret.fps + 0.1 / max(dt, 1e-3)
                turret.update(dets, dt)
                img = draw(frame, dets, det.names, turret)
            ok, jpg = cv2.imencode(".jpg", img, [cv2.IMWRITE_JPEG_QUALITY, 80])
            if ok:
                shared.publish(jpg.tobytes())
    except KeyboardInterrupt:
        log("stopping")
    finally:
        server.shutdown()
        server.server_close()
        hw.shutdown()
        cam.stop()


if __name__ == "__main__":
    main()

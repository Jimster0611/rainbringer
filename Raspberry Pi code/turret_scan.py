import time, subprocess
from adafruit_servokit import ServoKit
from gpiozero import OutputDevice

# ---------- servos (angles are the servo's own 0-180 numbers) ----------
PAN_CH, TILT_CH = 0, 4
PAN_CENTER,  PAN_RANGE  = 60, 30     # 60 = straight ahead, 90 = left, 30 = right (bigger number = left)
PAN_MIN, PAN_MAX = 30, 90            # hard limits for left/right (widen after testing)
PAN_RELEASE = True                   # go limp after each left/right move (turntable friction holds it, stops the grinding)
TILT_CENTER = 37                     # 37 = level (bigger number = gun up)
TILT_UP, TILT_DOWN = 13, 5           # nod: up to 50, down to 32
TILT_MIN, TILT_MAX = 32, 50          # hard limits - 60 grinds
PAN_DELAY, TILT_DELAY = 0.040, 0.100 # seconds per degree (bigger = slower)

# ---------- relay / water gun ----------
RELAY_PIN = 17
RELAY_ACTIVE_LOW = True
FIRE_ENABLED = True
FIRE_SECONDS = 2.0

kit = ServoKit(channels=16, frequency=50)
for ch in (PAN_CH, TILT_CH):
    kit.servo[ch].set_pulse_width_range(610, 2390)
relay = OutputDevice(RELAY_PIN, active_high=not RELAY_ACTIVE_LOW, initial_value=False)

LIMITS = {PAN_CH: (PAN_MIN, PAN_MAX), TILT_CH: (TILT_MIN, TILT_MAX)}
pos = {PAN_CH: PAN_CENTER, TILT_CH: TILT_CENTER}


def write(ch, angle):
    lo, hi = LIMITS[ch]
    kit.servo[ch].angle = max(lo, min(hi, angle))


def move_to(ch, target, step_delay):
    lo, hi = LIMITS[ch]
    target = max(lo, min(hi, target))
    while pos[ch] != target:
        pos[ch] += 1 if target > pos[ch] else -1
        write(ch, pos[ch])
        time.sleep(step_delay)


def pan(offset):
    write(PAN_CH, pos[PAN_CH])          # wake the servo up where it was left
    move_to(PAN_CH, PAN_CENTER + offset, PAN_DELAY)
    if PAN_RELEASE:
        time.sleep(0.3)                  # let it settle
        kit.servo[PAN_CH].angle = None   # go limp - no more straining/grinding while it waits


def tilt(offset):
    move_to(TILT_CH, TILT_CENTER + offset, TILT_DELAY)


def nod():
    tilt(TILT_UP)
    tilt(-TILT_DOWN)
    tilt(0)


def fire():
    if not FIRE_ENABLED:
        return
    relay.on()
    time.sleep(FIRE_SECONDS)
    relay.off()


try:
    write(PAN_CH, PAN_CENTER)
    write(TILT_CH, TILT_CENTER)
    time.sleep(1)
    while True:
        pan(PAN_RANGE);  nod();          time.sleep(0.8)   # left  (bigger number = left)
        pan(0);          nod(); fire();  time.sleep(0.8)   # centre - shoots
        pan(-PAN_RANGE); nod();          time.sleep(0.8)   # right (smaller number = right)
        pan(0)                                             # back to centre
        time.sleep(5)                                      # wait 5 s
except KeyboardInterrupt:
    pass
finally:
    relay.off()
    write(PAN_CH, PAN_CENTER)
    write(TILT_CH, TILT_CENTER)
    time.sleep(0.5)
    kit.servo[PAN_CH].angle = None       # leave left/right limp so it doesn't grind after stopping
    relay.close()
    # keep the relay OFF after the program exits
    subprocess.run(["pinctrl", "set", str(RELAY_PIN), "op", "dh" if RELAY_ACTIVE_LOW else "dl"])

# Rainbringer MK-1

A camera-guided water-gun turret: Raspberry Pi 5 (2 GB) + Camera Module 3 + PCA9685 servo driver,
two MG996R servos (pan + tilt), and a relay that fires the water gun. Built on the printed
"taubenturret" frame.

The Pi runs the camera, the AI detector (YOLO11n) and a small web server. You control it from any
browser on the same Wi-Fi: watch the live video, aim with your mouse, or let it aim and fire by itself.

[Assembly guide](docs/taubenturret-assembly.pdf) · [Wiring photos](docs/wiring/) · [Latest print files](3D%20prints/Latest%20versions/) · [Pi software](Raspberry%20Pi%20code/)

## Try the control panel without hardware

Run these commands from the repository root in PowerShell. The preview uses a simulated camera, detector, servos and relay.

```powershell
python -m venv .venv
.\.venv\Scripts\python.exe -m pip install -r requirements-preview.txt
.\.venv\Scripts\python.exe "Raspberry Pi code\ui_preview.py"
```

Open [the preview](http://localhost:8000) and stop it with Ctrl+C. The preview and Pi server listen on all interfaces. Use them on a trusted local network.

## Run on a configured Pi

Replace `piuser` and `raspberrypi.local` with the Pi's username and network address. See the setup section below for a fresh Pi.


1. Power on: Pi → servo power → water gun battery.
2. PC PowerShell: `ssh piuser@raspberrypi.local`
3. In that Pi window: `~/turret-env/bin/python ~/turret_vision.py`
4. Browser: **http://raspberrypi.local:8000**
5. Stop with **Ctrl+C** in the Pi window, then `sudo shutdown now` before unplugging.

---

## Project files

| Folder | What it is |
|---|---|
| `Raspberry Pi code/turret_vision.py` | **Main program.** Camera + AI detection + web control panel (Manual and Auto modes). |
| `Raspberry Pi code/ui_preview.py` | Control panel with simulated hardware and detections. |
| `docs/` | TaubenTurret assembly guide and annotated wiring photos. |
| `Raspberry Pi code/turret_scan.py` | Simple sweep: left, centre (fires), right, wait 5 s. No camera. On the Pi it's saved as `~/turret.py`. |
| `3D prints/Latest versions` | The newest edited parts (see below). |
| `3D prints/Original download` | The untouched taubenturret 3MF files. |
| `3D prints/Older versions` | Earlier edits, kept for reference. |
| `Arduino code (old)` | Sketches from before the switch to the Pi. |
| `Old coyote version/turret.py` | Earlier Pi idea that asked Gemini "is this a coyote?". Not used now. |

### Latest 3D parts
- `taubenturret_bambu(2)_axle43mm_T90.3mf` (plate 7): watergun bracket with the tower axle built in, 43 mm long, T tabs turned 90°.
- `taubenturret_bambu (1)_drive_mount_merged_fits20mm.3mf` (plate 8): drive adapter + left axle mount as **one piece**, round 19.4 mm pillar that fits through the tower lid's 20 mm hole.
- `taubenturret_bambu (1)_mount_left_22mm_post.3mf` (plate 8): alternative, **two parts**: left axle mount with a 21.6 mm post that turns in the frame's 22 mm hole with no ball bearing.

---

## Wiring (Raspberry Pi 5)

[Trigger wiring](docs/wiring/my_trigger_wiring_v2.png) · [Connector](docs/wiring/plug_circled.png) · [Relay terminals](docs/wiring/relay_com_no_nc.png) · [Trigger pins](docs/wiring/trigger_legs.png)


| From | To (Pi header pin) |
|---|---|
| PCA9685 VCC | 3.3V (pin 1), **not 5V** |
| PCA9685 SDA / SCL | GPIO2 (pin 3) / GPIO3 (pin 5) |
| PCA9685 GND | GND (pin 6) |
| PCA9685 V+ screw terminal | separate 5–6 V supply, 5 A or more. Never from the Pi |
| Pan servo / tilt servo | PCA9685 channel **0** / channel **4** (brown wire to GND) |
| Relay VCC / GND / IN | 5V (pin 4) / GND (pin 9) / GPIO17 (pin 11) |
| Water gun wires | relay **COM** and **NO** |
| Camera Module 3 | ribbon cable to the Pi camera port. Camera is fixed on the base |

All grounds must be connected together. The relay turns ON when IN is LOW; `/boot/firmware/config.txt`
contains `gpio=17=op,dh` so it stays off at power-up.

## Tested servo angles

| Servo | Centre | Safe range | Direction |
|---|---|---|---|
| Pan (ch 0) | 60 | 30–90 | bigger number = LEFT |
| Tilt (ch 4) | 37 (level) | 27–50 (27 = 10° down; 60 grinds) | bigger number = UP |

The turntable scrapes, so the pan servo goes limp when it's not moving (friction holds it in place).
These limits are set at the top of `turret_vision.py` (`PAN_MIN`, `TILT_MAX`, etc.).

---

## How to run it (step by step)

You need two kinds of PowerShell window on the PC. Look at the prompt to tell them apart:

| Window | Prompt looks like | Use it for |
|---|---|---|
| **PC window** | `PS C:\path\to\rainbringer>` | `ssh` (to log in) and `scp` (to copy files to the Pi) |
| **Pi window** | `piuser@raspberrypi:~ $` | running the turret program |

### 1. Power on (in this order)
1. Plug in the **Pi**. Wait about 30 s for it to boot (green light).
2. Turn on the **servo power supply** (PCA9685 red light).
3. Put the **water gun battery** in last.

The relay's IN1 light should be **off**. If it's lit, see Troubleshooting.

### 2. Log in to the Pi
Open a PowerShell window (a PC window) and run:
```powershell
ssh piuser@raspberrypi.local
```
Type your Pi password (nothing shows while typing; that's normal). The prompt changes to
`piuser@raspberrypi:~ $`. This window is now your **Pi window**.

### 3. Copy the latest code to the Pi (only after changing it)
Open a **second** PowerShell window (a PC window, *not* the Pi window) and run:
```powershell
scp ".\Raspberry Pi code\turret_vision.py" piuser@raspberrypi.local:~/turret_vision.py
```
Enter the Pi password when asked. Skip this step if the code hasn't changed since you last copied it.

### 4. Start the turret
In the **Pi window**:
```bash
~/turret-env/bin/python ~/turret_vision.py
```
It takes about 10–20 s to load. When it's ready it prints a line like:
```
control panel: http://raspberrypi.local:8000   (Ctrl+C to stop)
```
Leave this window open. Closing it stops the turret.

### 5. Open the control panel
On any computer or phone on the same Wi-Fi, open **http://raspberrypi.local:8000** in a browser.
You'll see the live camera with boxes around detected objects (the target gets a **violet** box, a person a **red** one).
It always starts in **manual**, and auto always starts in **standby**. The page is styled like jimmychau.ca by default; the round
palette button at the top right picks a theme (remembered per browser):
portfolio (light / dark / violet), storm, field ops, arcade, blueprint or water toy.
The themed fonts come from Google Fonts, so with no internet the page falls back to the normal system fonts.

### 6. Use it

**Manual mode (mouse control)**

| Do this | What happens |
|---|---|
| Move the mouse over the video | The gun turns to point where the mouse is |
| **Hold right-click** | Fires for as long as you hold (max 6 s per press) |
| Left-click (or **L**) | Locks / unlocks the aim, so you can move the mouse away |
| Arrow keys / WASD | Fine-tune the aim by 0.5° steps |
| **C** / **Centre** button | Points the gun straight ahead |
| Space | Also fires while held |

**Auto mode**
1. Pick what to shoot from the **Target** list (default: bottle).
2. Click **auto**. It starts in **standby**.
3. Pick one of the three **auto mode** cards under the video (the one that's on is highlighted, and
   "auto mode · …" above the cards names it):

| Auto mode | What it does |
|---|---|
| **standby** | Rests in the middle and ignores the target (it still draws boxes on the video) |
| **lock on** | Follows the target but never fires |
| **lock on + fire** | Follows the target and fires 1.5 s once it's aimed, then waits 5 s before firing again |

The label above the target list shows what it's doing, e.g. "searching for", "aiming at", "locked on · not firing".

The vision controller blocks firing when the detector reports a person (red box, "person in view · no fire" banner), and
people can't be chosen as a target. Detection can miss people. Switching modes returns to standby.

### 7. Calibrate the aim (do this once, and again if the camera or gun moves)
Until it's calibrated, the gun only roughly points where your mouse is, and Auto may miss. The "aim map" readout under the
video, and the **aim calibration** section below it (click to unfold), say whether it's calibrated.
1. In **Manual**, put the target object (e.g. a bottle) in view so it gets a **violet box**.
2. Move the mouse until the **real gun** points at it. Fine-tune with the arrow keys. A short squirt helps you check.
3. Left-click to lock the aim, then unfold **aim calibration** and click **save aim point**.
4. Move the bottle to a different spot (left, right, near, far, high, low) and repeat. **4–6 points** is good.

The points are saved on the Pi in `~/turret_calib.json`, so they persist between runs. **Clear** deletes them all.

### 8. Stop and shut down
1. In the Pi window press **Ctrl+C**. The gun recentres and the relay stays off.
2. Take out the water gun battery and turn off the servo power.
3. Shut the Pi down properly before unplugging:
   ```bash
   sudo shutdown now
   ```

### UI preview on the PC (no Pi needed)
To work on the control panel's look without the turret, run it on the PC with a pretend camera
(a drawn scene with a drifting bottle) and pretend servos/relay. Nothing physical moves.
From a PC window in this folder:
```powershell
.\.venv\Scripts\python.exe "Raspberry Pi code\ui_preview.py"
```
Then open **http://localhost:8000**. Add `--person` to have a person walk through every 20 s (to see
the no-fire warning). Preview aim points and target are kept in `Raspberry Pi code\preview_data\`, apart from the Pi's.
`.venv` is the PC's Python environment for this (numpy + OpenCV); recreate it with
`python -m venv .venv` then `.\.venv\Scripts\pip install numpy opencv-python-headless`.

### Simple sweep test (no camera)
To check the servos and relay without the camera, run the sweep program in the Pi window
(left, centre + fire, right, wait 5 s, repeat; Ctrl+C to stop):
```bash
~/turret-env/bin/python ~/turret.py
```

---

## Troubleshooting

| Problem | Fix |
|---|---|
| `ssh` can't connect / times out | Check the Pi has finished booting and is on the same Wi-Fi. If its address changed, find it on your router's device list (`raspberrypi`) or run `hostname -I` on the Pi, and use that instead of raspberrypi.local. |
| `scp` fails with "No such file" or "Invalid argument" | You ran it in the **Pi window**. Run `scp` in a **PC window** (`PS C:\path\to\rainbringer>`). |
| Browser page won't load | The program must be running in the Pi window. Check the address and the `:8000`. |
| "Address already in use" or "camera busy" when starting | An old copy is still running. In the Pi window: `pkill -f turret_vision.py`, then start it again. |
| Servos don't move | Servo power supply off or not wired to V+. Check the driver is seen: `i2cdetect -y 1` should show `40`. |
| Relay clicks but no water | Water gun battery missing or flat, or gun wires not on **COM** and **NO**. |
| Relay IN1 light on at boot (gun fires) | Run `pinctrl set 17 op dh` and check `/boot/firmware/config.txt` has `gpio=17=op,dh`. |
| Grinding noise | Pan scraping is the turntable and is normal. Tilt grinding means it's past its limit; keep `TILT_MAX` at 50 or below. |
| Gun points beside where the mouse is | Calibrate the aim (step 7). |
| Auto follows but never fires | It's on **lock on** (not **lock on + fire**), a person is in view, or it's in the 5 s cooldown. |
| Auto ignores the target | It's on **standby**. Pick **lock on** or **lock on + fire**. |
| Picture is blurry | The current Camera Module 3 is faulty (see Known issues). |
| Pi is very hot | Normal under constant detection without a fan; fit the Active Cooler. Check with `vcgencmd measure_temp`; it slows itself down at 85 °C. |

---

## Files in the Pi home directory
`turret_vision.py`, `turret.py` (sweep), `turret-env/` (Python environment), `yolo11n_ncnn_model/` (the detector),
`yolo11n.pt`, and settings the program writes itself: `turret_calib.json` (aim points), `turret_settings.json` (target).
(`turret_focus.json` is from an older version and is no longer used.)

## Setting up a new Pi from scratch
Already done on the current Pi. Only needed if you reinstall the SD card or use a new Pi (Raspberry Pi OS 64-bit, Bookworm or newer).

1. Turn on I2C: `sudo raspi-config` → Interface Options → I2C → Yes.
2. Keep the relay off at boot: `sudo nano /boot/firmware/config.txt`, add `gpio=17=op,dh` at the end, save, reboot.
3. Create the Python environment (it reuses the system's camera library):
   ```bash
   python3 -m venv --system-site-packages ~/turret-env
   ~/turret-env/bin/pip install adafruit-circuitpython-servokit
   ```
4. Install the detector (CPU-only PyTorch; `/tmp` is too small, so use a temp folder in home):
   ```bash
   mkdir -p ~/piptmp
   TMPDIR=~/piptmp ~/turret-env/bin/pip install --no-cache-dir torch torchvision --index-url https://download.pytorch.org/whl/cpu
   TMPDIR=~/piptmp ~/turret-env/bin/pip install --no-cache-dir ultralytics ncnn
   ```
5. Export the fast model (creates `~/yolo11n_ncnn_model`):
   ```bash
   cd ~ && ~/turret-env/bin/yolo export model=yolo11n.pt format=ncnn imgsz=320
   ```
6. Copy `turret_vision.py` (and `turret_scan.py` as `turret.py`) over with `scp`, then follow **How to run it**.

---

## What the detector can recognise (YOLO11n, COCO dataset, 80 objects)
person*, bicycle, car, motorcycle, airplane, bus, train, truck, boat, traffic light, fire hydrant, stop sign, parking meter, bench,
bird, cat, dog, horse, sheep, cow, elephant, bear, zebra, giraffe, backpack, umbrella, handbag, tie, suitcase, frisbee, skis,
snowboard, sports ball, kite, baseball bat, baseball glove, skateboard, surfboard, tennis racket, bottle, wine glass, cup, fork,
knife, spoon, bowl, banana, apple, sandwich, orange, broccoli, carrot, hot dog, pizza, donut, cake, chair, couch, potted plant, bed,
dining table, toilet, tv, laptop, mouse, remote, keyboard, cell phone, microwave, oven, toaster, sink, refrigerator, book, clock,
vase, scissors, teddy bear, hair drier, toothbrush.

\* detected only as a safety block. It can never be chosen as a target.

Anything else (for example a coyote or pigeon) needs a custom-trained model.

## Known issues
- The current Camera Module 3 is faulty: blurry at every distance, and the lens doesn't move when focused
  (tested 2026-11-29: focus motor detected, six lens positions gave identical photos). Replacement needed.
- The Pi runs hot under constant detection; fit the official Pi 5 Active Cooler.
- Aim calibration and Auto firing haven't been tested end to end on the real turret yet.

## License

Rainbringer's Python code and Arduino sketches are free software under the [GNU General Public License, version 3 or later](LICENSE) (`GPL-3.0-or-later`), matching [TaubenTurret's software license](https://github.com/MLWeber/taubenturret/blob/main/license_header.txt).

This license covers the software only. The 3D designs, assembly guide and wiring photos retain their respective terms.

## Design credit

Thanks to [MLWeber](https://github.com/MLWeber) for designing [TaubenTurret](https://github.com/MLWeber/taubenturret) and sharing the [3D models and parts list](https://makerworld.com/de/models/2801562-taubenturret-automated-pigeon-deterrent) and [assembly guide](docs/taubenturret-assembly.pdf). Rainbringer uses that frame with changes to the axle and drive mounts.

The original TaubenTurret 3MF files list the design license as CC BY-NC-SA.

## Build notes

- **Bolts and screws.** If you're building the original TaubenTurret, you'll need to buy the bolts and screws separately.
- **Servo fit.** The rotating heads on my servos were too large for the openings in the printed parts. Check the fit with your own servos before final assembly. You may need to widen the openings in the model and reprint the parts.
- **My workaround.** I didn't want to wait another couple of hours for a reprint, so I used the hot tip of a glue gun to melt back a little plastic around the openings until the servo heads fit.

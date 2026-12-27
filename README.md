# 2-axis light spot control for the HFSS
 
Closed-loop positioning of the light spot of one lamp of the High Flux Solar Simulator
(HFSS) at LRESE, EPFL. Semester project, fall 2026.
 
A Basler camera (acA1920-50gm) observes the target and a Python program finds the light
spot. The x/y pixel errors to a set point are sent to an Arduino Uno (Motor Shield Rev3),
which moves two Actuonix P16-S linear actuators with one pulse per axis. The same code
works with a laser pointer mounted on the lamp module, so it can be tested without the
lamp. This is why the code often calls the spot "laser".
 
This repository contains:
 
- the **Python code** for the camera, spot detection and control loop
- the **Arduino sketch** that drives the actuators
- the **CAD files** (STEP and Autodesk Inventor) of the aluminum mounting parts
- the **technical drawings** (PDF and DWG) used to manufacture them
 
## Code
 
| File | Purpose |
|---|---|
| `error_control.py` | Main program: camera, vision, control loop, logging, live windows. Run-time settings are at the top of the file. |
| `laser_vision.py` | Image processing: crop, blur, threshold, spot centroid. Contains the crop and threshold settings. |
| `camera.py` | Basler camera setup and frame timing |
| `vision_display.py` | Overlays, windows, plots, saving frames |
| `error_actuator.py` | Serial interface to the Arduino (error commands and manual moves) |
| `roi_check.py` | Tool: shows the full frame with the crop region and detection, for calibration |
| `test_vision.py` | Tool: shows every vision step on saved images (no hardware needed) |
| `error_and_steering_actuator/error_and_steering_actuator.ino` | Arduino sketch: takes x/y errors (`"<ex> <ey>"`) or manual moves (`"A e500, B r300"`). Contains the controller parameters of each axis. |
 
## CAD files and drawings
 
The CAD files are in the main folder, the drawings in [`drawings alu/`](drawings%20alu/).
All dimensions are in mm.
 
| Part | Quantity | CAD files | Drawing |
|---|---|---|---|
| Bracket, 60 × 70 × 8: screwed to an aluminum profile, holds one end of an actuator | 3 | `Mounting1_bottom_updated.stp` | `Mounting1_bottom_updated2.pdf`, `Mounting1_bottom_updated.dwg` |
| Clamp, back plate, 150 × 60 | 1 | `platte_back_1_alu.stp`, `.ipt` | `platte_back_1_alu.pdf`, `.dwg` |
| Clamp, front plate, 150 × 60 × 8 | 1 | `platte_front_1_alu.stp`, `.ipt` | `platte_front_1_alu.pdf`, `.dwg` |
| Pin, 23 long: pressed into each bracket and into the back plate, carries the actuator | 4 | `Pin.stp`, `.ipt` | Item 2 on the bracket and back plate drawings |
 
- The two clamp plates hold an existing panel of the lamp module between them and connect
  it to the rod of the vertical actuator. No holes have to be drilled in the HFSS.
- `Mounting1_bottom_updated.pdf` is an earlier version of the bracket drawing, without the
  pin lengths. Use `Mounting1_bottom_updated2.pdf`.
- `.stp` files open in any common CAD program; `.ipt` files need Autodesk Inventor.
 
## Wiring
 
| Image axis | Motor letter in manual commands | Motor shield terminals |
|---|---|---|
| x (horizontal) | `A` | B |
| y (vertical) | `B` | A |
 
The motor letters are **not** the same as the terminal letters on the shield. The actuators
need an external 12 V supply connected to the motor shield.
 
## Setup
 
1. In `error_and_steering_actuator.ino`, check the parameters of `axisX` and `axisY`
   (direction, deadband, gain, dead zone, loop gain, longest pulse). The gains depend on
   the mounting and have to be measured for each axis.
2. Upload the sketch to the Arduino (9600 baud), then close the Serial Monitor.
3. Run `pip install -r requirements.txt`. `pypylon` also needs the Basler pylon runtime.
4. In `error_control.py`, set `CAMERA_SERIAL`, `COM_PORT`, `EXPOSURE_US` and `GAIN`, and
   the set point `TARGET_X_PX`, `TARGET_Y_PX` (full-frame pixels, inside the crop).
5. Run `python roi_check.py` to check the crop region, exposure and detection. The crop
   and threshold are set in `laser_vision.py`.
6. Set `USE_ACTUATOR = True` in `error_control.py` to drive the motors. With `False`, only
   the camera, windows and logs run.
 
## Use
 
> **Warning:** with `USE_ACTUATOR = True`, the control loop starts moving the lamp by
> itself soon after the program starts. Loosen the clamping screws of the lamp first.
> The HFSS may only be operated by trained laboratory staff.
 
Run `python error_control.py`.
 
| Terminal command | Effect |
|---|---|
| `stop` or `s` | Pause the loop and stop both motors |
| `go` | Resume the loop |
| `A r2000` | Manual move: x motor, retract for 2000 ms (`e` = extend); pauses the loop |
| `A e500, B r300` | Move both motors at once |
| `q` | Quit |
 
| Key (in a program window) | Effect |
|---|---|
| `s` | Save the full camera frame. This does **not** stop the motors. |
| `v` | Start or stop recording a video |
| `q` | Quit |
 
To try the spot detection on saved images without any hardware, run `python test_vision.py`.
 
## Output folders
 
Created next to the scripts and not tracked by git:
 
- `images/`: saved camera frames; `test_vision.py` also opens images from here
- `videos/`: recordings of the live window
- `logs/`: CSV logs, one per frame (`samples_...`) and one per control step (`steps_...`)
 

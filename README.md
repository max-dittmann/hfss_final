# 2-axis laser spot control

Closed-loop positioning of a laser spot. A Basler camera (acA1920-50gm) finds the
spot, the x/y pixel errors to a target are sent to an Arduino Uno (Motor Shield Rev3),
and the Arduino moves two Actuonix P16-S linear actuators with one pulse per axis.

## Files

| File | Purpose |
|---|---|
| `error_control.py` | Main program: camera, vision, control loop, logging, live windows. All settings are at the top of the file. |
| `laser_vision.py` | Image processing: crop, blur, threshold, spot centroid |
| `camera.py` | Basler camera setup and frame timing |
| `vision_display.py` | Overlays, windows, plots, saving frames |
| `error_actuator.py` | Serial interface to the Arduino (error commands and manual moves) |
| `roi_check.py` | Tool: shows the full frame with the crop region and detection, for calibration |
| `test_vision.py` | Tool: shows every vision step on one saved image (no hardware needed) |
| `error_and_steering_actuator/error_and_steering_actuator.ino` | Arduino sketch: takes x/y errors (`"<ex> <ey>"`) or manual moves (`"A e500, B r300"`) |

## Setup

1. Upload `error_and_steering_actuator/error_and_steering_actuator.ino` to the Arduino (9600 baud).
2. `pip install -r requirements.txt` (pypylon also needs the Basler pylon runtime).
3. In `error_control.py`, set `CAMERA_SERIAL`, `COM_PORT`, and
   `USE_ACTUATOR = True` to drive the motors.
4. Run `python error_control.py`. The key and terminal commands are described in
   the file header.

Output folders (next to the scripts):
- `images/`: saved camera frames (`s` key); `test_vision.py` also opens images from here
- `videos/`: recordings of the live window (`v` key)
- `logs/`: per-frame and step CSV logs (created automatically)

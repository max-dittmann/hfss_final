"""
ROI calibration and camera tuning: the full camera frame with the crop drawn on it.

Shows the live, uncropped frame and overlays what laser_vision.py will process:
    - green rectangle: CROP_X0/CROP_Y0 (inclusive) to CROP_X1/CROP_Y1 (exclusive)
    - outside the crop is dimmed
    - red tint:        mask pixels (blurred crop > THRESHOLD), i.e. what is
                       detected as laser with the current camera settings
    - red circle:      detected spot centroid (x_ref, y_ref)
    - magenta cross:   TARGET_X_PX / TARGET_Y_PX from error_control.py
    - the mouse position in full-frame pixels, to read off new crop corners
    - spot area and saturation (max pixel value, number of pixels at 255 in the
      crop), to tune exposure and gain

Camera settings are adjusted live with the two sliders at the top of the window
(exposure in us, gain) or with the keys below. The values applied by the camera
are shown on the image. They are NOT written back to any file: press p to print
the lines to paste into error_control.py.

Start values, camera serial, crop, threshold and target come from
error_control.py / laser_vision.py, so this view matches what error_control.py
uses. No actuator, no serial port, no logging.

Keys (window focused):
    [ / ]   exposure / 1.25, * 1.25
    - / =   gain - / + GAIN_KEY_STEP
    r       reset exposure and gain to the values in error_control.py
    p       print EXPOSURE_US / GAIN to paste into error_control.py
    s       save the clean full frame (PNG, no overlays)
    q       quit (closing the window also quits)

Requires: pypylon, opencv-python, numpy
"""

import sys

import cv2
import numpy as np
from pypylon import pylon

import camera as cam
import error_control as ec
import laser_vision as lv
import vision_display as vd

# ---- Settings you can edit ------------------------------------------------
WINDOW_NAME = "ROI check (full frame)"
WINDOW_HEIGHT = 800            # initial window height in px (frame is scaled to fit)
DIM_OUTSIDE = 0.4              # brightness factor outside the crop (1.0 = no dimming)
SHOW_MASK_TINT = True          # tint the mask pixels red inside the crop
LINE_THICKNESS = 3             # px in the full frame (the window is scaled down)
TEXT_SCALE = 1.4               # font scale in full-frame px
EXPOSURE_SLIDER_MAX_US = 100000  # upper end of the exposure slider (the camera allows more)
EXPOSURE_KEY_FACTOR = 1.25     # [ and ] divide / multiply the exposure by this
GAIN_KEY_STEP = 10             # - and = change the gain by this
# ---------------------------------------------------------------------------

C_CROP = (0, 255, 0)           # green: crop rectangle
C_MASK = (0, 0, 255)           # red: mask tint
EXP_TRACKBAR = "exposure [us]"
GAIN_TRACKBAR = "gain"


class CameraSettings:
    """Exposure and gain of an open camera, applied once per change."""

    def __init__(self, camera):
        exp_node, exp_name = cam.get_feature(camera, "ExposureTime", "ExposureTimeAbs")
        gain_node, gain_name = cam.get_feature(camera, "Gain", "GainRaw")
        if exp_node is None or gain_node is None:
            raise RuntimeError("camera has no exposure and/or gain parameter")
        self.exposure = cam.Param(exp_node, exp_name)
        self.gain = cam.Param(gain_node, gain_name)
        self.exp_min = int(np.ceil(self.exposure.min))
        self.exp_max = int(min(self.exposure.max, EXPOSURE_SLIDER_MAX_US))
        self.gain_min = int(np.ceil(self.gain.min))
        self.gain_max = int(self.gain.max)

    def set_exposure(self, value):
        return float(self.exposure.set(max(self.exp_min, min(self.exp_max, value))))

    def set_gain(self, value):
        return float(self.gain.set(value))

    def values(self):
        return float(self.exposure.get()), float(self.gain.get())


class Sliders:
    """Exposure and gain trackbars on the image window.

    The callbacks only record the requested value; the main loop applies it to
    the camera, so the camera is only touched from one place.
    """

    def __init__(self, settings):
        self.requested_exposure = None
        self.requested_gain = None
        self._syncing = False          # True while the program itself moves a slider
        exp, gain = settings.values()
        cv2.createTrackbar(EXP_TRACKBAR, WINDOW_NAME, 0, settings.exp_max, self._on_exposure)
        cv2.createTrackbar(GAIN_TRACKBAR, WINDOW_NAME, 0, settings.gain_max, self._on_gain)
        try:
            cv2.setTrackbarMin(EXP_TRACKBAR, WINDOW_NAME, settings.exp_min)
            cv2.setTrackbarMin(GAIN_TRACKBAR, WINDOW_NAME, settings.gain_min)
        except cv2.error:
            pass                       # old OpenCV: the camera clamps values below its minimum
        self.sync(exp, gain)

    def _on_exposure(self, value):
        if not self._syncing:
            self.requested_exposure = value

    def _on_gain(self, value):
        if not self._syncing:
            self.requested_gain = value

    def sync(self, exposure, gain):
        """Move the sliders to the values the camera actually applied."""
        self._syncing = True
        cv2.setTrackbarPos(EXP_TRACKBAR, WINDOW_NAME, int(round(exposure)))
        cv2.setTrackbarPos(GAIN_TRACKBAR, WINDOW_NAME, int(round(gain)))
        self._syncing = False


def put_text(image, text, org, color=(255, 255, 255)):
    cv2.putText(image, text, org, cv2.FONT_HERSHEY_SIMPLEX, TEXT_SCALE, (0, 0, 0), 6, cv2.LINE_AA)
    cv2.putText(image, text, org, cv2.FONT_HERSHEY_SIMPLEX, TEXT_SCALE, color, 2, cv2.LINE_AA)


def draw_overlay(raw, mask, ref, exposure, gain, mouse):
    """Return a BGR copy of the full frame with crop, mask, spot, target and readouts."""
    display = cv2.cvtColor(raw, cv2.COLOR_GRAY2BGR)
    h, w = raw.shape[:2]
    roi = (slice(lv.CROP_Y0, lv.CROP_Y1), slice(lv.CROP_X0, lv.CROP_X1))

    if DIM_OUTSIDE < 1.0:
        inside = display[roi].copy()
        display = (display * DIM_OUTSIDE).astype(np.uint8)
        display[roi] = inside
    if SHOW_MASK_TINT and mask is not None:
        crop_view = display[roi]
        crop_view[mask > 0] = (0.5 * crop_view[mask > 0] + 0.5 * np.array(C_MASK)).astype(np.uint8)

    cv2.rectangle(display, (lv.CROP_X0, lv.CROP_Y0), (lv.CROP_X1 - 1, lv.CROP_Y1 - 1),
                  C_CROP, LINE_THICKNESS)
    tx, ty = round(ec.TARGET_X_PX), round(ec.TARGET_Y_PX)
    cv2.line(display, (tx, 0), (tx, h - 1), ec.C_TARGET, LINE_THICKNESS)
    cv2.line(display, (0, ty), (w - 1, ty), ec.C_TARGET, LINE_THICKNESS)
    if ref is not None and ref.found:
        c = (round(ref.x_ref), round(ref.y_ref))
        cv2.circle(display, c, 30, vd.C_REF_MARK, LINE_THICKNESS, cv2.LINE_AA)

    put_text(display, f"({lv.CROP_X0}, {lv.CROP_Y0})", (lv.CROP_X0 + 8, lv.CROP_Y0 + 40), C_CROP)
    put_text(display, f"({lv.CROP_X1}, {lv.CROP_Y1})", (lv.CROP_X1 - 330, lv.CROP_Y1 - 15), C_CROP)
    put_text(display, f"target ({ec.TARGET_X_PX:.0f}, {ec.TARGET_Y_PX:.0f})",
             (tx + 10, ty - 12), ec.C_TARGET)

    crop = raw[roi]
    n_sat = int(np.count_nonzero(crop == 255))
    if ref is None:
        spot = "spot: crop outside frame"
    elif ref.found:
        spot = f"spot x {ref.x_ref:.1f}  y {ref.y_ref:.1f}  area {ref.area_px} px"
    else:
        spot = f"no laser found (nothing above threshold {lv.THRESHOLD})"
    info = [
        f"exposure {exposure:.0f} us   gain {gain:.1f}",
        f"crop max {int(crop.max()) if crop.size else 0}   saturated {n_sat} px",
        spot,
        f"frame {w} x {h}   crop {lv.CROP_W} x {lv.CROP_H}",
        "[ ] exposure   - = gain   r reset   p print   s save   q quit",
    ]
    pos = mouse.position(raw.shape)
    if pos is not None:
        info.append(f"mouse x: {pos[0]}  y: {pos[1]}")
    for i, text in enumerate(info):
        put_text(display, text, (20, 50 + i * 50))
    return display


def print_settings(exposure, gain):
    print("Paste into error_control.py:")
    print(f"EXPOSURE_US = {exposure:.1f}")
    print(f"GAIN = {gain:g}")


def main():
    try:
        lv.validate_settings()
    except ValueError as e:
        print(f"ERROR: {e}")
        sys.exit(1)

    device = cam.find_device_by_serial(ec.CAMERA_SERIAL)
    if device is None:
        sys.exit(1)

    camera = None
    try:
        camera = pylon.InstantCamera(pylon.TlFactory.GetInstance().CreateDevice(device))
        camera.Open()
        print(f"Connected to {camera.GetDeviceInfo().GetModelName()} "
              f"(serial {camera.GetDeviceInfo().GetSerialNumber()})")
        cam.setup_camera(camera, ec.EXPOSURE_US, ec.GAIN)
        settings = CameraSettings(camera)
        start_exposure, start_gain = settings.values()
        print(f"Exposure slider {settings.exp_min}-{settings.exp_max} us, "
              f"gain slider {settings.gain_min}-{settings.gain_max}.")
        print(f"Crop: x {lv.CROP_X0}-{lv.CROP_X1}, y {lv.CROP_Y0}-{lv.CROP_Y1} "
              f"({lv.CROP_W} x {lv.CROP_H} px), threshold {lv.THRESHOLD}, "
              f"target ({ec.TARGET_X_PX:.0f}, {ec.TARGET_Y_PX:.0f})")

        cv2.namedWindow(WINDOW_NAME, cv2.WINDOW_NORMAL | cv2.WINDOW_KEEPRATIO)
        sliders = Sliders(settings)
        mouse = vd.MouseTracker()
        cv2.setMouseCallback(WINDOW_NAME, mouse.on_mouse)
        window_sized = False
        crop_ok = True

        camera.StartGrabbing(pylon.GrabStrategy_LatestImageOnly)
        print("Running. Sliders or [ ] - = to adjust, p to print the values, q to quit.")
        while camera.IsGrabbing():
            # Apply slider changes (from the callbacks) to the camera.
            if sliders.requested_exposure is not None or sliders.requested_gain is not None:
                if sliders.requested_exposure is not None:
                    settings.set_exposure(sliders.requested_exposure)
                if sliders.requested_gain is not None:
                    settings.set_gain(sliders.requested_gain)
                sliders.requested_exposure = sliders.requested_gain = None
                sliders.sync(*settings.values())

            grab = camera.RetrieveResult(5000, pylon.TimeoutHandling_ThrowException)
            try:
                if not grab.GrabSucceeded():
                    continue
                raw = grab.Array.copy()
                h, w = raw.shape[:2]
                if not window_sized:
                    crop_ok = lv.crop_fits(raw.shape)
                    if not crop_ok:
                        print(f"WARNING: crop x {lv.CROP_X0}-{lv.CROP_X1}, "
                              f"y {lv.CROP_Y0}-{lv.CROP_Y1} does not fit inside the "
                              f"{w} x {h} px frame; no detection, fix laser_vision.py.")
                    cv2.resizeWindow(WINDOW_NAME, round(WINDOW_HEIGHT * w / h), WINDOW_HEIGHT)
                    window_sized = True

                mask, ref = None, None
                if crop_ok:
                    _, _, mask, ref = lv.process_frame(raw)
                exposure, gain = settings.values()
                cv2.imshow(WINDOW_NAME, draw_overlay(raw, mask, ref, exposure, gain, mouse))

                key = cv2.waitKey(1) & 0xFF
                if key == ord('q'):
                    break
                elif key == ord('['):
                    settings.set_exposure(exposure / EXPOSURE_KEY_FACTOR)
                elif key == ord(']'):
                    settings.set_exposure(exposure * EXPOSURE_KEY_FACTOR)
                elif key == ord('-'):
                    settings.set_gain(gain - GAIN_KEY_STEP)
                elif key == ord('='):
                    settings.set_gain(gain + GAIN_KEY_STEP)
                elif key == ord('r'):
                    settings.set_exposure(start_exposure)
                    settings.set_gain(start_gain)
                elif key == ord('p'):
                    print_settings(exposure, gain)
                elif key == ord('s'):
                    vd.save_frame(raw, f"roicheck_exp{exposure:.0f}us_gain{gain:.1f}", ec.SAVE_DIR)
                if key in (ord('['), ord(']'), ord('-'), ord('='), ord('r')):
                    sliders.sync(*settings.values())
                if cv2.getWindowProperty(WINDOW_NAME, cv2.WND_PROP_VISIBLE) < 1:
                    break              # window closed with the X button
            finally:
                grab.Release()
        if camera.IsOpen():
            print_settings(*settings.values())   # last values, so they are not lost
    finally:
        if camera is not None:
            try:
                if camera.IsGrabbing():
                    camera.StopGrabbing()
                if camera.IsOpen():
                    camera.Close()
            except Exception as e:
                print(f"WARNING: could not close the camera cleanly ({e}).")
        cv2.destroyAllWindows()


if __name__ == "__main__":
    main()

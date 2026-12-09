"""
Basler camera helpers for error_control.py.

Everything that talks to the camera: finding it by serial number, turning off
the auto modes, forcing Mono8, applying a fixed exposure and gain, reading the
timestamp tick frequency, and converting camera timestamps to host time
(FrameTiming).

This module has no settings of its own: every value is passed in by the caller
(error_control.py), so all parameters are configured in one place.

Requires: pypylon
"""

from collections import deque
import sys

from pypylon import pylon

BLOCK_ID_MAX = 65535           # GigE Vision 1.x block IDs are 16 bit (1-65535, 0 is skipped)


# ===========================================================================
# Parameters
# ===========================================================================

def get_feature(camera, *candidate_names):
    """Return (node, name) for the first parameter that exists on this camera."""
    for name in candidate_names:
        try:
            node = getattr(camera, name)
            _ = node.Value          # raises if the feature isn't available
            return node, name
        except Exception:
            continue
    return None, None


class Param:
    """Read, clamp, and set a camera parameter safely."""

    def __init__(self, node, name):
        self.node = node
        self.name = name
        self.is_int = isinstance(node.Value, int)

    @property
    def min(self):
        return self.node.Min

    @property
    def max(self):
        return self.node.Max

    def get(self):
        return self.node.Value

    def set(self, value):
        value = max(self.min, min(self.max, value))
        if self.is_int:
            value = int(round(value))
            inc = getattr(self.node, "Inc", 1) or 1
            value = self.min + ((value - self.min) // inc) * inc
        self.node.Value = value
        return self.node.Value


def turn_off_auto(camera):
    for auto_name in ("ExposureAuto", "GainAuto"):
        try:
            getattr(camera, auto_name).Value = "Off"
        except Exception:
            pass


def force_mono8(camera):
    """The display and saved PNGs assume 8-bit frames, so make sure they are Mono8."""
    try:
        if camera.PixelFormat.Value != "Mono8":
            camera.PixelFormat.Value = "Mono8"
            print("PixelFormat set to Mono8.")
    except Exception as e:
        print(f"Warning: could not set PixelFormat to Mono8 ({e}).")


def find_device_by_serial(serial):
    tl_factory = pylon.TlFactory.GetInstance()
    devices = tl_factory.EnumerateDevices()
    for device in devices:
        if device.GetSerialNumber() == serial:
            return device
    print(f"Camera with serial {serial} was not found. Detected devices:")
    for device in devices:
        print(f"  - {device.GetModelName()} (serial {device.GetSerialNumber()})")
    return None


def apply_fixed_value(param, requested, label, unit):
    """Set a parameter once, warn if the camera clamped or rounded it, return the actual value."""
    actual = param.set(requested)
    if abs(float(actual) - float(requested)) > 1e-6:
        print(f"Note: requested {label} {requested} {unit} -> camera applied {actual} {unit} "
              f"(allowed range [{param.min}, {param.max}]).")
    return float(actual)


def setup_camera(camera, exposure_us, gain):
    """Turn off auto modes, force Mono8, apply the fixed exposure and gain.

    exposure_us: requested exposure in microseconds. gain: requested gain, or
    None for the camera's minimum gain. Returns (exposure_us, gain_value) as
    applied by the camera; exits if the camera has no exposure/gain parameters.
    """
    turn_off_auto(camera)
    force_mono8(camera)

    exp_node, exp_name = get_feature(camera, "ExposureTime", "ExposureTimeAbs")
    gain_node, gain_name = get_feature(camera, "Gain", "GainRaw")
    if exp_node is None or gain_node is None:
        print("Could not find exposure and/or gain parameters on this camera.")
        sys.exit(1)                # the caller's finally closes the camera

    exposure = Param(exp_node, exp_name)
    gain_param = Param(gain_node, gain_name)

    # Apply the fixed values once; they do not change while the program runs.
    requested_gain = gain_param.min if gain is None else gain
    exposure_applied = apply_fixed_value(exposure, exposure_us, "exposure", "us")
    gain_value = apply_fixed_value(gain_param, requested_gain, "gain", "")

    print(f"Exposure ({exp_name}): {exposure_applied:.0f} us  (fixed)")
    print(f"Gain ({gain_name}):     {gain_value:.1f}  (fixed)")
    return exposure_applied, gain_value


def read_timing_info(camera):
    """Print the resulting frame rate and return the timestamp tick frequency in Hz.

    Only reads camera parameters; no acquisition setting is changed.
    """
    rate_node, rate_name = get_feature(camera, "ResultingFrameRate", "ResultingFrameRateAbs")
    if rate_node is not None:
        print(f"Resulting frame rate ({rate_name}): {rate_node.Value:.2f} fps")
    else:
        print("Resulting frame rate: not available on this camera.")

    tick_node, tick_name = get_feature(camera, "GevTimestampTickFrequency")
    if tick_node is not None and tick_node.Value > 0:
        tick_hz = float(tick_node.Value)
        print(f"Timestamps: {tick_name} = {tick_hz:.0f} Hz")
    else:
        tick_hz = 1e9
        print("Timestamps: no GevTimestampTickFrequency, assuming nanoseconds (1 GHz).")
    return tick_hz


# ===========================================================================
# Frame timing
# ===========================================================================

class FrameTiming:
    """Camera timestamps -> host time, frame-number gaps and timing statistics.

    tick_hz: timestamp tick frequency (from read_timing_info).
    exposure_us: applied exposure; the time of a frame is the middle of its exposure.
    offset_frames: frames used for the camera -> host time offset.
    fps_window_s: the measured frame rate is averaged over this time.
    timing_frames: processing / loop times are averaged over this many frames.
    """

    def __init__(self, tick_hz, exposure_us, offset_frames, fps_window_s, timing_frames):
        self.tick_hz = tick_hz
        self.half_exposure_s = exposure_us / 2e6
        self.fps_window_s = fps_window_s
        self.offsets = deque(maxlen=offset_frames)     # host receive time - camera time (s)
        self.frame_times = deque()                     # camera times of the last ~fps_window_s
        self.processing_ms = deque(maxlen=timing_frames)
        self.loop_ms = deque(maxlen=timing_frames)
        self.use_block_id = None                       # decided at the first frame
        self.prev_number = None
        self.skipped = 0

    def frame_number(self, grab):
        """grab.BlockID, or grab.ImageNumber if this camera/transport has no BlockID."""
        if self.use_block_id is None:
            try:
                self.use_block_id = grab.BlockID < 2 ** 63   # UINT64_MAX means "not supported"
            except Exception:
                self.use_block_id = False
            print(f"Frame numbers: {'BlockID' if self.use_block_id else 'ImageNumber'}")
        return int(grab.BlockID if self.use_block_id else grab.ImageNumber)

    def add_frame(self, host_receive_s, timestamp_ticks, number):
        """Register a frame; return (camera_time_s, host time of the middle of its exposure)."""
        camera_time_s = timestamp_ticks / self.tick_hz

        # Camera time -> host time. host_receive - camera_time is the true clock
        # offset plus a delay (readout, transfer, waiting in the driver) that varies
        # from frame to frame and is never negative. The minimum over the last
        # offset_frames frames is the frame with the least transfer delay, so it is
        # the best estimate of the offset; a window instead of the all-time minimum
        # follows a slow drift between the two clocks.
        self.offsets.append(host_receive_s - camera_time_s)
        host_mid_s = camera_time_s + self.half_exposure_s + min(self.offsets)

        # Skipped frames = gaps in the frame number (frames dropped on the way or
        # replaced by a newer one under GrabStrategy_LatestImageOnly).
        if self.prev_number is not None:
            if number > self.prev_number:
                self.skipped += number - self.prev_number - 1
            elif self.use_block_id and number < self.prev_number:
                # 16-bit BlockID wrapped around (0 is skipped after 65535).
                self.skipped += max(0, BLOCK_ID_MAX - self.prev_number + number - 1)
        self.prev_number = number

        self.frame_times.append(camera_time_s)
        while camera_time_s - self.frame_times[0] > self.fps_window_s:
            self.frame_times.popleft()
        return camera_time_s, host_mid_s

    def measured_fps(self):
        if len(self.frame_times) < 2 or self.frame_times[-1] <= self.frame_times[0]:
            return None
        return (len(self.frame_times) - 1) / (self.frame_times[-1] - self.frame_times[0])

    def summary(self):
        """One-line diagnostics for the plot window."""
        fps = self.measured_fps()
        parts = ["fps --" if fps is None else f"{fps:.1f} fps"]
        if self.processing_ms:
            parts.append(f"proc {sum(self.processing_ms) / len(self.processing_ms):.1f} ms")
        if self.loop_ms:
            parts.append(f"loop {sum(self.loop_ms) / len(self.loop_ms):.1f} ms")
        parts.append(f"skipped {self.skipped}")
        return "   ".join(parts)

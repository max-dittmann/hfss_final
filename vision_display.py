"""
Display helpers for error_control.py: text overlays, laser markers, windows,
mouse position, saving frames, and the "x_ref over time" plot.

This module has no settings of its own: sizes, time spans and folders are
passed in by the caller (error_control.py). Only window names, colors and the
plot layout are defined here. Crop coordinates come from laser_vision.py.

Requires: opencv-python, numpy, laser_vision.py in the same folder
"""

from datetime import datetime
import math

import cv2
import numpy as np

import laser_vision as lv

WINDOW_NAME = "Basler acA1920-50gm"
MASK_WINDOW = "Binary mask"
PLOT_WINDOW = "x_ref / y_ref over time"

# Marker colors in the live window (BGR)
C_REF_MARK = (0, 0, 255)       # red: circle + cross at (x_ref, y_ref)

# x_ref plot layout (margins around the plot area, in px) and colors (BGR)
P_LEFT, P_RIGHT, P_TOP, P_BOTTOM = 70, 20, 35, 45
C_BG = (30, 30, 30)
C_GRID = (70, 70, 70)
C_AXIS = (200, 200, 200)
C_TEXT = (230, 230, 230)
C_TRACE = (0, 200, 255)        # orange: x_ref samples
C_PULSE_BAND = (85, 55, 25)    # dark blue: pulse running
C_PULSE_TEXT = (255, 200, 120)


# ===========================================================================
# Text and markers
# ===========================================================================

def put_outlined_text(image, text, org):
    """White text with a 1 px black outline at org (bottom-left of the text).

    The outline is the thickness-1 text shifted by 1 px in all 8 directions. A
    thicker putText is not used for the outline because OpenCV adds the thickness
    to every character's advance, so a thick outline drifts away from thin text.
    Colors are given as 3-tuples so the text is white/black on both grayscale and
    BGR images (a plain 255 would be blue on a BGR image).
    """
    x, y = org
    for dx in (-1, 0, 1):
        for dy in (-1, 0, 1):
            if dx or dy:
                cv2.putText(image, text, (x + dx, y + dy), cv2.FONT_HERSHEY_SIMPLEX, 0.7,
                            (0, 0, 0), 1, cv2.LINE_AA)
    cv2.putText(image, text, (x, y), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (255, 255, 255), 1, cv2.LINE_AA)


def draw_text_lines(image, lines, dim_background=False):
    """Draw white text with a black outline in the top-left corner.

    dim_background=True first darkens the image to 1/4 brightness behind each line,
    so the text stays readable on bright areas (e.g. white pixels of a binary mask)
    while what lies underneath is still visible.
    """
    y = 30
    for text in lines:
        if dim_background:
            (tw, th), baseline = cv2.getTextSize(text, cv2.FONT_HERSHEY_SIMPLEX, 0.7, 1)
            image[max(0, y - th - 6):y + baseline + 4, 9:15 + tw + 6] //= 4
        put_outlined_text(image, text, (15, y))
        y += 30


def draw_text_bottom_right(image, text):
    """Draw white text with a black outline, right-aligned in the bottom-right corner."""
    font = cv2.FONT_HERSHEY_SIMPLEX
    (tw, _), baseline = cv2.getTextSize(text, font, 0.7, 1)
    x = image.shape[1] - 15 - tw
    y = image.shape[0] - 15 - baseline
    put_outlined_text(image, text, (x, y))


def draw_laser_reference(display, ref):
    """If the laser spot was found, draw the reference marker at (x_ref, y_ref).

    `display` is the BGR crop shown in the live window; full-frame positions are
    converted to crop coordinates. Lines use 4 fractional bits (shift=4) so the
    sub-pixel positions are drawn without rounding to whole pixels.
    """
    if not ref.found:
        return
    shift, scale = 4, 16

    # Circle + cross at (x_ref, y_ref).
    cx, cy = ref.x_ref - lv.CROP_X0, ref.y_ref - lv.CROP_Y0
    cv2.circle(display, (round(cx * scale), round(cy * scale)), 8 * scale, C_REF_MARK, 1, cv2.LINE_AA, shift)
    for dx, dy in ((12, 0), (0, 12)):
        cv2.line(display, (round((cx - dx) * scale), round((cy - dy) * scale)),
                 (round((cx + dx) * scale), round((cy + dy) * scale)), C_REF_MARK, 1, cv2.LINE_AA, shift)


# ===========================================================================
# Windows, mouse, saving
# ===========================================================================

def crop_window_size(height):
    """Initial live/mask window size with the aspect ratio of the crop and the given height."""
    return int(round(height * lv.CROP_W / lv.CROP_H)), height


def setup_windows(size, show_camera):
    """Create the windows.

    show_camera=True: live window on the left, "Binary mask" directly to its
    right, x_ref plot below. show_camera=False: only the x_ref plot, top-left.
    """
    if show_camera:
        cv2.namedWindow(WINDOW_NAME, cv2.WINDOW_NORMAL)
        cv2.resizeWindow(WINDOW_NAME, *size)
        cv2.moveWindow(WINDOW_NAME, 0, 0)
        cv2.namedWindow(MASK_WINDOW, cv2.WINDOW_NORMAL)
        cv2.resizeWindow(MASK_WINDOW, *size)
        cv2.moveWindow(MASK_WINDOW, size[0] + 20, 0)   # +20 leaves room for the window frame
    cv2.namedWindow(PLOT_WINDOW, cv2.WINDOW_AUTOSIZE)
    cv2.moveWindow(PLOT_WINDOW, 0, size[1] + 40 if show_camera else 0)   # +40: title bar


class MouseTracker:
    """Remember the last mouse position over the image window.

    On the Win32 HighGUI backend the callback already reports pixels of the
    displayed image even when the WINDOW_NORMAL window is resized, so no
    window-to-image scaling is needed here. The displayed image is the crop,
    so the caller adds CROP_X0 / CROP_Y0 to get full-frame coordinates.
    """

    def __init__(self):
        self.x = None               # None until the mouse has entered the window
        self.y = None

    def on_mouse(self, event, x, y, flags, param):
        self.x, self.y = x, y

    def position(self, shape):
        """Return (x, y) clamped to an image of the given shape, or None."""
        if self.x is None:
            return None
        h, w = shape[:2]
        return max(0, min(w - 1, self.x)), max(0, min(h - 1, self.y))


def save_frame(frame, tag, save_dir):
    """Save a raw frame as PNG named img_<timestamp>_<tag>.png in save_dir (a Path)."""
    save_dir.mkdir(parents=True, exist_ok=True)
    stamp = datetime.now().strftime("%Y-%m-%d_%H-%M-%S")
    path = save_dir / f"img_{stamp}_{tag}.png"

    # Avoid overwriting if two saves happen within the same second.
    counter = 1
    while path.exists():
        path = save_dir / f"img_{stamp}_{tag}_{counter}.png"
        counter += 1

    if cv2.imwrite(str(path), frame):
        print(f"Saved: {path}")
    else:
        print(f"ERROR: could not save image to {path}")


# ===========================================================================
# x_ref plot
# ===========================================================================

def nice_step(span, max_ticks):
    """Tick step of 1, 2 or 5 x 10^n that gives at most about max_ticks ticks over span."""
    raw = span / max_ticks
    mag = 10 ** math.floor(math.log10(raw))
    for m in (1, 2, 5):
        if m * mag >= raw:
            return m * mag
    return 10 * mag


def y_axis_range(values, min_span):
    """(lo, hi) of the y-axis: data range + 10 % padding, at least min_span."""
    if not values:
        return float(lv.CROP_X0), float(lv.CROP_X1)     # nothing to show yet: whole crop
    lo, hi = min(values), max(values)
    pad = 0.1 * (hi - lo)
    lo, hi = lo - pad, hi + pad
    if hi - lo < min_span:
        mid = (lo + hi) / 2
        lo, hi = mid - min_span / 2, mid + min_span / 2
    return lo, hi


def draw_xref_plot(samples, pulses, now, diag_text, window_s, size, min_span, readout=None):
    """Return a BGR image of x_ref over the last window_s seconds.

    samples: (host_time, x_ref or None) per frame, oldest first. pulses:
    (command, t_start, t_end or None) in host time. now: host time at the right
    edge. size: (w, h) of the image in px. min_span: smallest y-axis span (px).
    readout: optional text shown after the "x_ref [px]" label (e.g. the current
    value when the live window is hidden). Drawn from scratch each frame. Points
    use 4 fractional bits (shift=4) so they are not rounded to whole pixels.
    """
    shift, scale = 4, 16
    w, h = size
    img = np.full((h, w, 3), C_BG, dtype=np.uint8)
    x0, x1 = P_LEFT, w - P_RIGHT               # left / right of the plot area
    y0, y1 = P_TOP, h - P_BOTTOM               # top / bottom of the plot area
    t_min = now - window_s
    font = cv2.FONT_HERSHEY_SIMPLEX

    # No upper limit: the newest frame can map up to ~exposure/2 after "now" (the
    # offset includes the exposure), it is then drawn just right of the plot area.
    visible = [(t, x) for t, x in samples if t >= t_min]
    lo, hi = y_axis_range([x for _, x in visible if x is not None], min_span)

    def px_x(t):
        return x0 + (t - t_min) / window_s * (x1 - x0)

    def px_y(v):
        return y1 - (v - lo) / (hi - lo) * (y1 - y0)

    # Pulse bands first, so the grid and the data are drawn on top.
    for command, t_start, t_end in pulses:
        t_end = now if t_end is None else t_end
        if t_end < t_min or t_start > now:
            continue
        xa = int(round(px_x(max(t_start, t_min))))
        xb = max(xa + 1, int(round(px_x(min(t_end, now)))))   # at least 2 px wide
        cv2.rectangle(img, (xa, y0), (xb, y1), C_PULSE_BAND, -1)
        cv2.putText(img, command.split()[0], (xa + 3, y0 + 14), font, 0.45, C_PULSE_TEXT, 1, cv2.LINE_AA)

    # Vertical grid + x labels (s relative to now)
    t_step = nice_step(window_s, 10)
    k = 0
    while k * t_step <= window_s + 1e-9:
        x = int(round(px_x(now - k * t_step)))
        cv2.line(img, (x, y0), (x, y1), C_GRID, 1)
        label = f"{-k * t_step:g}"
        (tw, _), _ = cv2.getTextSize(label, font, 0.45, 1)
        cv2.putText(img, label, (x - tw // 2, y1 + 18), font, 0.45, C_TEXT, 1, cv2.LINE_AA)
        k += 1

    # Horizontal grid + y labels (full-frame px)
    y_step = nice_step(hi - lo, 5)
    decimals = max(0, -math.floor(math.log10(y_step)))
    v = math.ceil(lo / y_step) * y_step
    while v <= hi:
        y = int(round(px_y(v)))
        cv2.line(img, (x0, y), (x1, y), C_GRID, 1)
        label = f"{v:.{decimals}f}"
        (tw, _), _ = cv2.getTextSize(label, font, 0.45, 1)
        cv2.putText(img, label, (x0 - 8 - tw, y + 5), font, 0.45, C_TEXT, 1, cv2.LINE_AA)
        v += y_step

    # Axes and labels
    cv2.line(img, (x0, y0), (x0, y1), C_AXIS, 1)
    cv2.line(img, (x0, y1), (x1, y1), C_AXIS, 1)
    cv2.putText(img, "time relative to now [s]", ((x0 + x1) // 2 - 95, y1 + 38),
                font, 0.5, C_TEXT, 1, cv2.LINE_AA)
    y_label = "x_ref [px]" if readout is None else f"x_ref [px]   {readout}"
    cv2.putText(img, y_label, (8, 22), font, 0.5, C_TEXT, 1, cv2.LINE_AA)

    # Data: line segments between consecutive found samples (a missing laser
    # starts a new segment), then a small dot per sample.
    segments, current = [], []
    for t, x in visible:
        if x is None:
            if current:
                segments.append(current)
            current = []
        else:
            current.append((round(px_x(t) * scale), round(px_y(x) * scale)))
    if current:
        segments.append(current)
    for seg in segments:
        if len(seg) > 1:
            cv2.polylines(img, [np.array(seg, dtype=np.int32)], False, C_TRACE, 1, cv2.LINE_AA, shift)
        for point in seg:
            cv2.circle(img, point, 2 * scale, C_TRACE, -1, cv2.LINE_AA, shift)
    if not segments:
        cv2.putText(img, "no laser found", ((x0 + x1) // 2 - 60, (y0 + y1) // 2),
                    font, 0.6, C_TEXT, 1, cv2.LINE_AA)

    # Diagnostics in the top-right corner
    (tw, _), _ = cv2.getTextSize(diag_text, font, 0.45, 1)
    cv2.putText(img, diag_text, (x1 - tw, 22), font, 0.45, C_TEXT, 1, cv2.LINE_AA)
    return img

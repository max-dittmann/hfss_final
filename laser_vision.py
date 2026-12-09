"""
Image processing for the laser spot (no camera, no windows, no keyboard).

Pipeline for one full 8-bit mono frame (process_frame):
    1. Crop to the region of interest CROP_X0/CROP_Y0 (top-left, inclusive) to
       CROP_X1/CROP_Y1 (bottom-right, exclusive), full-frame pixels. The crop
       is a NumPy view of the raw frame.
    2. Gaussian blur of BLUR_KSIZE_X x BLUR_KSIZE_Y px (sigma computed from the
       kernel size).                                           (smooth_frame)
    3. Binarization with the fixed threshold THRESHOLD: pixels of the blurred
       crop strictly above it become 255, all others 0.            (binarize)
    4. Laser reference point: the centroid (mean x, mean y) of ALL white pixels
       of the mask, unweighted, sub-pixel, in full-frame coordinates, returned
       as (x_ref, y_ref) with the number of white pixels. There is no size
       limit; only an empty mask means "no laser found".  (find_laser_reference)

Usage:
    import laser_vision as lv

    lv.validate_settings()          # once at startup; raises ValueError if invalid
    crop, smoothed, mask, result = lv.process_frame(raw)
    if result.found:
        print(result.x_ref, result.y_ref)

All positions in LaserReference are FULL-FRAME pixels.

Requires: opencv-python, numpy
"""

from dataclasses import dataclass
import cv2
import math
import numpy as np

# ---- Settings you can edit ------------------------------------------------
CROP_X0, CROP_Y0 = 634, 231     # top-left corner (inclusive), full-frame pixels
CROP_X1, CROP_Y1 = 1580, 1169   # bottom-right corner (exclusive), full-frame pixels
BLUR_KSIZE_X = 7               # Gaussian kernel width in px (must be odd)
BLUR_KSIZE_Y = 7               # Gaussian kernel height in px (must be odd)
THRESHOLD = 100                # 0-254: blurred pixels strictly above this are white
# ---------------------------------------------------------------------------

CROP_W, CROP_H = CROP_X1 - CROP_X0, CROP_Y1 - CROP_Y0


# ===========================================================================
# Settings validation
# ===========================================================================

def check_blur_settings():
    """Raise ValueError unless both Gaussian kernel sizes are positive odd integers."""
    for name, value in (("BLUR_KSIZE_X", BLUR_KSIZE_X), ("BLUR_KSIZE_Y", BLUR_KSIZE_Y)):
        if isinstance(value, bool) or not isinstance(value, int) or value <= 0 or value % 2 == 0:
            raise ValueError(f"{name} = {value!r} is not valid. "
                             f"Gaussian kernel sizes must be positive odd integers (1, 3, 5, ...).")


def check_threshold_settings():
    """Raise ValueError unless 0 <= THRESHOLD <= 254."""
    if (isinstance(THRESHOLD, bool) or not isinstance(THRESHOLD, (int, float))
            or not 0 <= THRESHOLD <= 254):
        raise ValueError(f"THRESHOLD = {THRESHOLD!r} is not valid. "
                         f"It must be a number from 0 to 254.")


def validate_settings():
    """Check all settings; raises ValueError if one is invalid."""
    check_blur_settings()
    check_threshold_settings()


def crop_fits(frame_shape):
    """True if the crop region lies inside a frame of the given shape (h, w, ...)."""
    frame_h, frame_w = frame_shape[:2]
    return 0 <= CROP_X0 < CROP_X1 <= frame_w and 0 <= CROP_Y0 < CROP_Y1 <= frame_h


# ===========================================================================
# Pipeline steps
# ===========================================================================

def smooth_frame(crop):
    """Return a Gaussian-smoothed copy of a clean (overlay-free) cropped frame.

    Kernel is BLUR_KSIZE_X x BLUR_KSIZE_Y px; sigma = 0 lets OpenCV compute it
    from the kernel size.
    """
    return cv2.GaussianBlur(crop, (BLUR_KSIZE_X, BLUR_KSIZE_Y), sigmaX=0, sigmaY=0)


def binarize(smoothed):
    """Return the mask of a blurred crop: 255 where > THRESHOLD, else 0 (uint8)."""
    _, mask = cv2.threshold(smoothed, THRESHOLD, 255, cv2.THRESH_BINARY)
    return mask


@dataclass
class LaserReference:
    """Result of find_laser_reference. Positions are FULL-FRAME pixels."""
    found: bool
    area_px: int                   # number of white pixels in the mask
    x_ref: float = math.nan        # centroid x of the white pixels
    y_ref: float = math.nan        # centroid y of the white pixels
    threshold: float = math.nan    # binarization threshold used (set by process_frame)


def find_laser_reference(mask):
    """Centroid of all white pixels of the mask, as a LaserReference.

    Unweighted mean of the white pixel positions, converted to full-frame
    coordinates. found = False only if the mask has no white pixel.
    """
    m = cv2.moments(mask, binaryImage=True)
    area = int(m["m00"])
    if area == 0:
        return LaserReference(found=False, area_px=0)
    return LaserReference(
        found=True,
        area_px=area,
        x_ref=m["m10"] / m["m00"] + CROP_X0,
        y_ref=m["m01"] / m["m00"] + CROP_Y0,
    )


def process_frame(raw):
    """Run the whole pipeline on a full raw 8-bit mono frame.

    Returns (crop, smoothed, mask, result):
        crop     : the region of interest, a VIEW of raw (do not draw on it)
        smoothed : Gaussian-blurred crop (uint8)
        mask     : binary mask of the blurred crop (uint8, 0 / 255)
        result   : LaserReference, with result.threshold = THRESHOLD
    The crop must fit inside the frame (see crop_fits).
    """
    crop = raw[CROP_Y0:CROP_Y1, CROP_X0:CROP_X1]
    smoothed = smooth_frame(crop)
    mask = binarize(smoothed)
    result = find_laser_reference(mask)
    result.threshold = float(THRESHOLD)
    return crop, smoothed, mask, result

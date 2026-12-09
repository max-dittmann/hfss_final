"""
Show every step of laser_vision.py applied to ONE saved image, each step in
its own window, without camera, Arduino or control loop.

Windows (all resizable):
    0 raw          full frame, crop region drawn as a yellow rectangle
    1 crop         region of interest CROP_X0..X1 x CROP_Y0..Y1
    2 blurred      Gaussian BLUR_KSIZE_X x BLUR_KSIZE_Y
    3 mask         blurred pixels > THRESHOLD are white
    4 contour      only the contours (outer edges) of the white regions of
                   the mask, in green on black, with their count
    5 mask result  mask with the white pixels outlined in green and the
                   centroid (x_ref, y_ref) marked with a red cross
    6 result       the same outlines and cross drawn on the crop

Usage (from this folder):
    python test_vision.py               # file dialog: pick one or several images
    python test_vision.py all           # all PNGs in DEFAULT_DIR
    python test_vision.py 5             # 6th PNG in DEFAULT_DIR (0 = first)
    python test_vision.py image.png     # a specific file

Keys (with an image window focused): n = next, p = previous (within the
selected images), o = open the file dialog again, s = save the 7 step images
of the current image, a = save them for all selected images, q / Esc = quit.

Saved images go to a SAVE_SUBDIR folder next to the source image, named
<image name>_<step>.png (e.g. img_..._3_mask.png). They are saved at full
resolution with the overlays drawn (yellow rectangle, green outlines, cross).
Edit the settings at the top of laser_vision.py and rerun to tune them.
"""

import sys
from pathlib import Path

import cv2
import numpy as np

import laser_vision as lv

DEFAULT_DIR = Path(__file__).resolve().parent / "images"   # where error_control.py saves frames
WINDOW_H = 500                 # initial height of each window on screen, px
SAVE_SUBDIR = "vision_steps"   # step images are saved in <source folder>/SAVE_SUBDIR

WINDOWS = ["0 raw", "1 crop", "2 blurred", "3 mask", "4 contour", "5 mask result", "6 result"]


def choose_files(start_dir):
    """Open a Windows file dialog; return the chosen image paths (may be empty)."""
    import tkinter as tk
    from tkinter import filedialog

    root = tk.Tk()
    root.withdraw()                    # no empty main window
    root.attributes("-topmost", True)  # dialog in front of the OpenCV windows
    names = filedialog.askopenfilenames(
        parent=root, title="Select image(s) - Ctrl/Shift-click for several",
        initialdir=str(start_dir),
        filetypes=[("Images", "*.png *.bmp *.tif *.tiff *.jpg"), ("All files", "*.*")])
    root.destroy()
    return [Path(n) for n in names]


def pick_images(args):
    """(list of image paths to browse, index of the first one to show)."""
    folder_images = sorted(DEFAULT_DIR.glob("*.png"))
    if not args:
        return choose_files(DEFAULT_DIR), 0
    arg = args[0]
    if arg == "all":
        return folder_images, 0
    if arg.isdigit():
        return folder_images, int(arg)
    path = Path(arg)
    images = sorted(path.parent.glob("*.png"))
    return images, images.index(path) if path in images else 0


def show_window(name, img):
    """Show an image in a resizable window whose initial height is WINDOW_H."""
    cv2.namedWindow(name, cv2.WINDOW_NORMAL)
    h, w = img.shape[:2]
    cv2.resizeWindow(name, round(w * WINDOW_H / h), WINDOW_H)
    cv2.imshow(name, img)


def process_and_show(path, show=True):
    """Run the pipeline on one image; show the steps; return [(window name, image), ...].

    Returns None if the image cannot be read or the crop does not fit.
    """
    raw = cv2.imread(str(path), cv2.IMREAD_GRAYSCALE)
    if raw is None:
        print(f"{path.name}: could not read")
        return None
    if not lv.crop_fits(raw.shape):
        print(f"{path.name}: crop does not fit inside {raw.shape[1]} x {raw.shape[0]} px")
        return None

    crop, smoothed, mask, r = lv.process_frame(raw)

    print(f"\n{path.name}  ({raw.shape[1]} x {raw.shape[0]} px)")
    print(f"  0 raw      min {raw.min()}  max {raw.max()}  mean {raw.mean():.1f}")
    print(f"  1 crop     x {lv.CROP_X0}-{lv.CROP_X1}, y {lv.CROP_Y0}-{lv.CROP_Y1}  "
          f"({lv.CROP_W} x {lv.CROP_H} px)  max {crop.max()}")
    print(f"  2 blurred  {lv.BLUR_KSIZE_X} x {lv.BLUR_KSIZE_Y} px  max {smoothed.max()}")
    print(f"  3 mask     > {lv.THRESHOLD}  ->  {r.area_px} white px")
    if r.found:
        status = f"x_ref {r.x_ref:.2f}  y_ref {r.y_ref:.2f}  ({r.area_px} white px)"
    else:
        status = "NOT FOUND (mask is empty)"

    # 0 raw with the crop rectangle
    raw_view = cv2.cvtColor(raw, cv2.COLOR_GRAY2BGR)
    cv2.rectangle(raw_view, (lv.CROP_X0, lv.CROP_Y0), (lv.CROP_X1 - 1, lv.CROP_Y1 - 1),
                  (0, 255, 255), 3)

    # 4 mask result / 5 result: white regions outlined and the centroid, drawn
    # once on the mask and once on the crop
    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)

    def draw_result(base):
        view = cv2.cvtColor(base, cv2.COLOR_GRAY2BGR)
        cv2.drawContours(view, contours, -1, (0, 255, 0), 1)
        if r.found:
            c = (round(r.x_ref - lv.CROP_X0), round(r.y_ref - lv.CROP_Y0))
            cv2.drawMarker(view, c, (0, 0, 255), cv2.MARKER_CROSS, 40, 2)
        cv2.putText(view, status, (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 255, 255), 2)
        return view

    contour_view = np.zeros((*mask.shape, 3), np.uint8)
    cv2.drawContours(contour_view, contours, -1, (0, 255, 0), 1)
    cv2.putText(contour_view, f"{len(contours)} contour(s)", (10, 30),
                cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 255, 255), 2)
    print(f"  4 contour  {len(contours)} contour(s)")
    print(f"  6 result   {status}")
    mask_result_view = draw_result(mask)
    result_view = draw_result(crop)

    steps = list(zip(WINDOWS, [raw_view, crop, smoothed, mask, contour_view, mask_result_view, result_view]))
    if show:
        for name, img in steps:
            show_window(name, img)
            cv2.setWindowTitle(name, f"{name}  -  {path.name}")
    return steps


def save_steps(path, steps):
    """Save each step image as <source folder>/SAVE_SUBDIR/<stem>_<step>.png."""
    out_dir = path.parent / SAVE_SUBDIR
    out_dir.mkdir(parents=True, exist_ok=True)
    for name, img in steps:
        out = out_dir / f"{path.stem}_{name.replace(' ', '_')}.png"
        if not cv2.imwrite(str(out), img):
            print(f"  ERROR: could not save {out}")
    print(f"  saved {len(steps)} step images to {out_dir}")


def main():
    lv.validate_settings()
    images, i = pick_images(sys.argv[1:])
    if not images:
        print("No images selected / found.")
        return
    i = max(0, min(i, len(images) - 1))
    print("Keys: n = next image, p = previous, o = open other image(s), "
          "s = save steps, a = save steps of all images, q / Esc = quit")
    while True:
        steps = process_and_show(images[i])
        key = cv2.waitKey(0) & 0xFF
        if key in (ord("q"), 27):
            break
        if key == ord("s"):
            if steps is not None:
                save_steps(images[i], steps)
        elif key == ord("a"):
            for path in images:
                all_steps = process_and_show(path, show=False)
                if all_steps is not None:
                    save_steps(path, all_steps)
        if key == ord("o"):
            chosen = choose_files(images[i].parent)
            if chosen:                 # cancel keeps the current selection
                images, i = chosen, 0
        elif key == ord("n"):
            i = (i + 1) % len(images)
        elif key == ord("p"):
            i = (i - 1) % len(images)
    cv2.destroyAllWindows()


if __name__ == "__main__":
    main()

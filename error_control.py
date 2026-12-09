"""
Closed-loop 2-axis laser spot positioning with the Basler acA1920-50gm (mono)
and two Arduino actuators: every SEND_INTERVAL_S the x and y pixel errors of the
current frame are sent to the Arduino, which turns them into one pulse per axis,
both started together (error_and_steering_actuator.ino). x and y are IMAGE axes: the x
actuator is on the shield's B terminals, the y actuator on the A terminals.

ARDUINO SKETCH TO UPLOAD (required with USE_ACTUATOR = True):
    error_and_steering_actuator/error_and_steering_actuator.ino   (in this folder; the TWO-AXIS version)
    The sketch must answer READY at startup and "OK x <dir> <ms> y <dir> <ms>"
    then DONE to a line "<error_x> <error_y>" (9600 baud, COM_PORT below).
    It also accepts manual motor commands ("A r2000", see Terminal commands).
    With a different sketch the first tick fails with
    "Unexpected reply from the Arduino".

Modules (all in this folder):
    laser_vision.py      image processing (crop, blur, fixed threshold, centroid)
    camera.py            camera setup and frame timing
    vision_display.py    overlays, windows, saving frames
    error_actuator.py    Arduino actuators, 2-axis error protocol
    error_and_steering_actuator/error_and_steering_actuator.ino   the Arduino sketch (pulse length, deadband,
                         direction of a positive error are set there, per axis)
All run-time parameters are set in the settings block below and passed to the
modules (the crop and processing parameters stay in laser_vision.py).

Camera / windows:
    Exposure and gain are set once at startup from EXPOSURE_US and GAIN and stay
    fixed; auto-exposure and auto-gain are turned OFF. The camera still captures
    the full sensor; the crop set in laser_vision.py is done in software. If the
    crop does not fit inside the frame, the program prints an error and exits.

    SHOW_CAMERA = True:
        Live window: a circle + cross at the spot (x_ref, y_ref) (red), the
        target crosshair (magenta), the x_ref / y_ref / area readout or "no
        laser found", target and errors, and the line
        "loop: running / paused / disabled   last: <last reply>".
        Hovering the mouse shows the FULL-FRAME pixel coordinates under the
        cursor in the bottom-right corner.
        "Binary mask" window (to the right): the mask of the current frame with
        the pipeline and the threshold used.
    SHOW_CAMERA = False:
        The live and mask windows are not opened (frames are still grabbed and
        processed). The current x_ref and y_ref are shown in the plot window
        instead, next to the "x_ref [px]" and "y_ref [px]" labels.
    The "x_ref / y_ref over time" window is always shown.

Terminal commands (read by a background thread, so the camera loop never waits):
    go           resume the loop (errors are sent to the Arduino)
    stop  or  s  pause the loop and stop both motors (running pulses are cut short)
    q            quit the whole program
    A r2000      manual move, same commands as motor_hold_2motors: motor A = x,
    B e500 200   B = y; e/r = extend/retract; ms; optional PWM (default 255);
    A e500, B r300   both motors at once. Lower case works, at most 30000 ms.
                 A manual move PAUSES the loop (so the controller does not undo
                 it) and returns at once: "stop" cuts it short, "go" resumes the
                 loop once it has ended. It shows as a band labelled e.g. "e2000"
                 in the plots and as "manual xe2000" in pulse_command of the CSV.
    anything else prints this list.
With USE_ACTUATOR = True the Arduino is connected first, before the camera is
opened. If that fails, the program prints
    ERROR: could not connect to the actuator on <COM_PORT> (<reason>). Close the
    Serial Monitor or set USE_ACTUATOR = False.
and exits. Otherwise the loop STARTS RUNNING: errors are sent from the first
SEND_INTERVAL_S tick on, without typing "go"; the startup line
    Loop running: errors sent every 1.0 s. Type stop (or s) to pause, go to resume, q to quit.
says so. After an actuator error (ERR reply, unexpected reply or timeout) the
motors are stopped and the loop pauses; type "go" to continue. Close the Arduino
IDE Serial Monitor before running this program. The two-axis error_and_steering_actuator.ino
must be uploaded; the single-axis sketch answers "OK r 154", which is reported
as an unexpected reply.
USE_ACTUATOR = False runs the camera without the Arduino: the serial port is
never opened (opening it resets the Arduino), the loop reads "disabled", and
"go" answers "Actuator disabled; nothing is sent." Windows, keys, the plot, the
per-frame log and the step log work as usual, and the error is still printed.

Target and loop (one tick every SEND_INTERVAL_S):
    (TARGET_X_PX, TARGET_Y_PX) is the target position of the laser spot
    (full-frame px; must lie inside the crop). At each tick
    error_x = TARGET_X_PX - x_ref and error_y = TARGET_Y_PX - y_ref of the
    current frame (no averaging). The first
    tick is one interval after grabbing starts; if the camera loop falls behind
    by more than one interval, the next tick is scheduled from now instead of
    running a burst. SEND_INTERVAL_S must be > 0; below 0.6 s (longest pulse
    500 ms + settling) a warning is printed, and many ticks will be skipped.
    One console line per tick, t = seconds since grabbing started:
        no laser in the frame:        t = 12.0 s   no laser found
        loop paused or disabled:      t = 12.0 s   x_ref = 712.34 px   y_ref = 503.10 px   error x = -12.34 px   y = 6.90 px   (not sent)
        still moving or settling:     t = 12.0 s   skipped (settling)
        sent (loop running):          t = 12.0 s   x_ref = ...   -> OK x e 154 y r 80 ... DONE (157 ms)
                                      ... -> OK x none y none   (both inside the Arduino's deadband)
    Skip rule: a tick is skipped while a pulse is still running, or while the
    current frame number is below (frames processed when the last pulse ended)
    + SETTLE_FRAMES, so the next errors are measured on a frame exposed after
    the movement.
    Sending and waiting for DONE run in a background control thread, so the
    camera loop never waits for the Arduino. The camera loop only decides
    whether to send and hands the errors over.
    Live window: the target is a magenta crosshair over the full crop, and the
    text overlay has the lines "target = (1000.0, 700.0) px" and
    "error x = -12.34 px   y = 6.90 px" ("error = --" when no laser is found).
    Plots: a horizontal magenta line labelled "target" in each; the y-axis range
    always includes the target.

Measuring each pulse:
    When the Arduino reports DONE (both pulses have ended), the number N of
    frames processed so far is noted and the control thread waits for frame
    N + SETTLE_FRAMES (the frame right after DONE may have been exposed while
    moving), at most AFTER_TIMEOUT_S. Its x_ref / y_ref are x_after / y_after;
    delta_x_px = x_after - x_ref and delta_y_px = y_after - y_ref (the position
    the errors were computed from).

Timing (camera timestamps, nothing in the acquisition settings is changed):
    The time of a frame is the middle of its exposure: timestamp + exposure / 2.
    Camera time is mapped to host time (time.perf_counter, used for the pulses)
    with offset = min over the last OFFSET_FRAMES frames of
    (host receive time - camera time). See camera.FrameTiming.

"x_ref / y_ref over time" window (two plots side by side, PLOT_SIZE px each):
    x_ref (left) and y_ref (right) of the last PLOT_WINDOW_S seconds vs. time
    relative to now. Frames without a laser break the line. A pulse of an axis
    is a shaded band in that axis' plot, from sending the errors to DONE (the
    end of the longer of the two pulses), labelled with direction and ms (e.g.
    "e154"). The y-axes autoscale (10 % padding, at least PLOT_MIN_SPAN_PX).
    Top-right of the x plot: measured frame rate, processing time of
    process_frame and of the whole loop iteration (mean of the last
    TIMING_FRAMES frames), and the number of skipped frames since start.
    The plots are drawn by draw_ref_plot() in this file (a copy of
    vision_display.draw_xref_plot with the target line added, for either axis).

Per-frame log: every frame is written to logs/samples_<YYYY-MM-DD_HH-MM-SS>.csv
(one new file per run, flushed about every SAMPLE_FLUSH_S and on exit):
    host_time_s, camera_time_s, block_id, x_ref, y_ref, area_px,
    pulse_active, pulse_command, processing_ms
x_ref and y_ref are empty when no laser was found (empty mask); area_px is the
number of white pixels in the mask.
pulse_active is 1 if the middle of the exposure (mapped to host time) lies
inside a pulse; pulse_command is then e.g. "xe154 yr80" ("-" for an axis
without a pulse, e.g. "xe154 y-").

Step log: one row per tick in logs/steps_<YYYY-MM-DD_HH-MM-SS>.csv (one new file
per run, flushed after every row):
    host_time_s, t_s, loop_running, x_ref, y_ref, error_x_px, error_y_px, sent,
    reply, direction_x, pulse_x_ms, direction_y, pulse_y_ms, duration_ms,
    x_after, y_after, delta_x_px, delta_y_px
reply is the Arduino reply ("OK x e 154 y none", "OK x none y none",
"OK x e 154 y r 80 STOPPED" when the pulses were cut short), or "not sent",
"no laser", "skipped", "ERR ...". Cells that do not apply are empty. A sent
tick's row is written when its pulses have ended and x_after / y_after are known.

Threads: the console thread (stop) and the control thread (send_errors) use the
serial port; both hold serial_lock while talking to it and check the quit flag
first. While waiting for DONE the control thread polls the loop state, so
"stop" cuts a running pulse short and frees the port at once. Data shared with
the camera loop is protected by the lock in SharedState. At shutdown the main
thread waits for the port to be free, then stops the motor and closes it.

Keys (with any of the program's windows focused, so also with SHOW_CAMERA = False):
    s = save the FULL raw frame as PNG (uncropped, no overlay)
    v = start / stop recording the live window (crop + overlays) as a video
    q = quit (same as "q" in the terminal)
Saved file names: img_<timestamp>_exp<exposure>us_gain<gain>.png
Videos: VIDEO_DIR/video_<timestamp>.mp4, one per 'v' press, at the measured camera
frame rate (RECORD_ON_START = True starts one right away). A red "REC" dot shows
in the live window while recording; it is not in the video. Also works with
SHOW_CAMERA = False (the live image is then built only for the video). The file
is finished when you press 'v' again or quit.

On exit (always): motor stopped and port closed, grabbing stopped and camera
closed, sample and step CSVs closed, windows destroyed.

Requires: pypylon, opencv-python, numpy, pyserial, and laser_vision.py,
          camera.py, vision_display.py, error_actuator.py in the same folder
"""

from collections import deque, namedtuple
from datetime import datetime
from pathlib import Path
import csv
import math
import queue
import sys
import threading
import time

import cv2
import numpy as np
from pypylon import pylon

import laser_vision as lv
import camera as cam
import vision_display as vd
from error_actuator import (ErrorActuator, ActuatorError, MOTOR_AXIS,
                            is_manual_command, parse_manual)

# ===========================================================================
# Settings you can edit
# ===========================================================================

# Display
SHOW_CAMERA = True             # True: live view + binary mask windows; False: plots only
LIVE_WINDOW_SIZE = (960, 600)  # its height sets the initial live/mask window height (w, h) in px

# Camera
CAMERA_SERIAL = "24018822"     # your Basler, so it never grabs the emulator
EXPOSURE_US = 30000.0          # fixed exposure time in microseconds
GAIN = 50                   # fixed gain; None -> the camera's minimum gain #1000 for laser

# Actuator
USE_ACTUATOR = False   # False -> never open the serial port; camera, windows and logs only
COM_PORT = "COM10"
BAUD = 9600
SETTLE_FRAMES = 2              # x/y_after are taken from frame N + SETTLE_FRAMES, where N is
                               # the number of frames processed when DONE arrived
AFTER_TIMEOUT_S = 3.0          # give up waiting for that frame after this long
SHUTDOWN_WAIT_S = 3.0          # longest the port can stay busy (500 ms pulse + replies)

# Target
TARGET_X_PX = 1100.0      # target x position of the laser spot (full-frame px)
TARGET_Y_PX = 800.0       # target y position of the laser spot (full-frame px)
SEND_INTERVAL_S = 3.0     # errors are printed and, when the loop runs, sent this often (s)
MIN_SEND_INTERVAL_S = 0.6 # warning below this (longest pulse 500 ms + settling)

# Files
SAVE_DIR = Path(__file__).resolve().parent / "images"   # saved frames, next to this script

# Video of the live window ('v' starts / stops a recording)
VIDEO_DIR = Path(__file__).resolve().parent / "videos"  # videos are saved as video_<timestamp>.mp4 here
VIDEO_CODEC = "mp4v"           # MP4 that plays in Windows' Media Player / VLC
VIDEO_FPS_FALLBACK = 30.0      # used if the measured camera frame rate is not known yet
RECORD_ON_START = False        # True: start recording as soon as the camera runs
SAMPLE_LOG_DIR = "logs"        # per-frame and step CSV folder; relative to this script's folder
SAMPLE_FLUSH_S = 1.0           # the per-frame CSV is flushed this often

# x_ref / y_ref plots
PLOT_WINDOW_S = 10.0           # time span shown in the plots (s)
PLOT_SIZE = (900, 350)         # size of each plot (w, h) in px; shown side by side
PLOT_MIN_SPAN_PX = 5.0         # smallest y-axis span (full-frame px)

# Timing statistics
OFFSET_FRAMES = 100            # frames used for the camera -> host time offset
FPS_WINDOW_S = 1.0             # measured frame rate is averaged over this time
TIMING_FRAMES = 30             # processing / loop times are averaged over this many frames

# ===========================================================================

SAMPLE_CSV_HEADER = ["host_time_s", "camera_time_s", "block_id", "x_ref", "y_ref", "area_px",
                     "pulse_active", "pulse_command", "processing_ms"]
STEP_CSV_HEADER = ["host_time_s", "t_s", "loop_running", "x_ref", "y_ref", "error_x_px",
                   "error_y_px", "sent", "reply", "direction_x", "pulse_x_ms", "direction_y",
                   "pulse_y_ms", "duration_ms", "x_after", "y_after", "delta_x_px", "delta_y_px"]

# Marker color (BGR), next to vision_display's C_REF_MARK
C_TARGET = (255, 0, 255)       # magenta: target (live window and plots)

# One tick of the loop handed to the control thread.
Step = namedtuple("Step", "host_time t x_ref y_ref error_x error_y")


def script_relative(path_text):
    """Path from the settings; a relative path is relative to this script's folder."""
    path = Path(path_text)
    return path if path.is_absolute() else Path(__file__).resolve().parent / path


# ===========================================================================
# Data shared between the camera loop, the console and the control thread
# ===========================================================================

class SharedState:
    """Latest result, frame counter, loop state, last reply, pulse times and quit flag.

    Every field is read and written only while holding `cond`, a Condition on a
    threading.Lock. publish_frame() also wakes up a thread that waits for a new
    frame, so no polling is needed.
    """

    def __init__(self):
        self.cond = threading.Condition(threading.Lock())
        self.frame_count = 0           # frames processed so far
        self.latest = None             # LaserReference of frame number frame_count
        self.loop_mode = "disabled"    # "running", "paused" or "disabled" (no actuator)
        self.last_reply = "--"         # last Arduino reply, shown in the live window
        self.step_busy = False         # an error was handed to the control thread and its
                                       # pulse has not ended yet
        self.end_frame_count = None    # frames processed when the last pulse ended
        self.quit = False
        self.pulses = deque()          # [command, t_start, t_end] in host time (perf_counter);
                                       # t_end is None while the pulse is running

    def begin_pulse(self, command, t_start):
        """Record a pulse that started at host time t_start; return its entry for end_pulse()."""
        entry = [command, t_start, None]
        with self.cond:
            self.pulses.append(entry)
        return entry

    def end_pulse(self, entry):
        with self.cond:
            entry[2] = time.perf_counter()

    def add_manual_pulse(self, command, t_start, t_end):
        """Record a manual move with its planned end (shown in the plots and the CSV)."""
        with self.cond:
            self.pulses.append([command, t_start, t_end])

    def cut_pulses(self, t):
        """Motors stopped at host time t: end every pulse planned to run longer."""
        with self.cond:
            for p in self.pulses:
                if p[2] is not None and p[2] > t:
                    p[2] = t

    def recent_pulses(self, t_min):
        """Drop pulses that ended before t_min; return the rest as (command, t_start, t_end)."""
        with self.cond:
            while self.pulses and self.pulses[0][2] is not None and self.pulses[0][2] < t_min:
                self.pulses.popleft()
            return [tuple(p) for p in self.pulses]

    def publish_frame(self, result):
        """Store the result of a newly processed frame; return (loop status text, quit)."""
        with self.cond:
            self.frame_count += 1
            self.latest = result
            self.cond.notify_all()
            return f"loop: {self.loop_mode}   last: {self.last_reply}", self.quit

    def wait_for_frame(self, min_count, timeout_s):
        """Wait until frame number min_count has been processed.

        Returns (reached, x_ref, y_ref): reached is False on timeout or quit;
        x_ref / y_ref are the latest frame's, or None if no laser was found in it.
        """
        with self.cond:
            self.cond.wait_for(lambda: self.frame_count >= min_count or self.quit, timeout_s)
            if self.frame_count < min_count or not self.latest.found:
                return self.frame_count >= min_count, None, None
            return True, self.latest.x_ref, self.latest.y_ref

    def try_start_step(self):
        """Decide what to do at a tick: "send", "skipped", "paused" or "disabled".

        "send" also marks the step as busy, so the next tick is skipped until the
        pulse has ended and SETTLE_FRAMES more frames have been processed.
        """
        with self.cond:
            if self.loop_mode != "running":
                return self.loop_mode
            settling = (self.end_frame_count is not None
                        and self.frame_count < self.end_frame_count + SETTLE_FRAMES)
            if self.step_busy or settling:
                return "skipped"
            self.step_busy = True
            return "send"

    def finish_step(self, pulse_ended):
        """The control thread is done with a step; return the frame count at its end.

        pulse_ended: the motor moved (DONE, or STOPPED early), so the next ticks
        wait for SETTLE_FRAMES new frames.
        """
        with self.cond:
            self.step_busy = False
            if pulse_ended:
                self.end_frame_count = self.frame_count
            return self.frame_count

    def set_loop_mode(self, mode):
        with self.cond:
            self.loop_mode = mode

    def loop_running(self):
        with self.cond:
            return self.loop_mode == "running"

    def set_last_reply(self, text):
        with self.cond:
            self.last_reply = text

    def request_quit(self):
        with self.cond:
            self.quit = True
            self.cond.notify_all()

    def quitting(self):
        with self.cond:
            return self.quit


# ===========================================================================
# Step log and console lines
# ===========================================================================

def format_csv_x(x):
    return "" if x is None else f"{x:.3f}"


def step_line(step):
    """Start of the console line of a tick with a laser: t, x_ref, y_ref and errors."""
    return (f"t = {step.t:.1f} s   x_ref = {step.x_ref:.2f} px   y_ref = {step.y_ref:.2f} px   "
            f"error x = {step.error_x:.2f} px   y = {step.error_y:.2f} px")


def difference(a, b):
    return a - b if a is not None and b is not None else None


class StepLog:
    """One row per tick, one new file per run, flushed after every row.

    Written by the camera loop (ticks that send nothing) and by the control
    thread (sent ticks), so every write holds `lock`.
    """

    def __init__(self):
        folder = script_relative(SAMPLE_LOG_DIR)
        folder.mkdir(parents=True, exist_ok=True)
        stamp = datetime.now().strftime("%Y-%m-%d_%H-%M-%S")
        self.path = folder / f"steps_{stamp}.csv"
        self.lock = threading.Lock()
        self.file = open(self.path, "w", newline="", encoding="utf-8")
        self.writer = csv.writer(self.file)
        self.writer.writerow(STEP_CSV_HEADER)
        self.file.flush()

    def write(self, host_time_s, t_s, loop_running, step, sent, reply,
              pulse_x=None, pulse_y=None, duration_s=None, x_after=None, y_after=None):
        """step: the Step of this tick, or None when no laser was found.
        pulse_x / pulse_y: AxisPulse of each axis, or None if that axis did not move."""
        if step is None:
            x_ref = y_ref = error_x = error_y = None
        else:
            x_ref, y_ref, error_x, error_y = step.x_ref, step.y_ref, step.error_x, step.error_y
        with self.lock:
            if self.file.closed:       # a late row from the control thread at shutdown
                return
            self.writer.writerow([
                f"{host_time_s:.6f}",
                f"{t_s:.3f}",
                1 if loop_running else 0,
                format_csv_x(x_ref),
                format_csv_x(y_ref),
                format_csv_x(error_x),
                format_csv_x(error_y),
                1 if sent else 0,
                reply,
                "" if pulse_x is None else pulse_x.direction,
                "" if pulse_x is None else pulse_x.pulse_ms,
                "" if pulse_y is None else pulse_y.direction,
                "" if pulse_y is None else pulse_y.pulse_ms,
                "" if duration_s is None else f"{duration_s * 1000:.1f}",
                format_csv_x(x_after),
                format_csv_x(y_after),
                format_csv_x(difference(x_after, x_ref)),
                format_csv_x(difference(y_after, y_ref)),
            ])
            self.file.flush()

    def close(self):
        with self.lock:
            self.file.close()


# ===========================================================================
# Console (background thread)
# ===========================================================================

MANUAL_SETTLE_S = 0.2              # "go" waits this long after a manual move has ended


def print_commands():
    print("Terminal commands: go = start the loop, stop (or s) = pause the loop and "
          "stop the motors, q = quit,\n"
          "  manual move (pauses the loop): A r2000 = x motor retract 2000 ms, "
          "B e500 200 = y motor extend 500 ms at PWM 200, A e500, B r300 = both")


class ActuatorConsole(threading.Thread):
    """Daemon thread: reads go / stop / q with input().

    "stop" uses the serial port: it holds `serial_lock` and first checks the quit
    flag, like the control thread; the main thread takes the same lock before
    closing the port at shutdown.
    """

    def __init__(self, actuator, state, serial_lock):
        super().__init__(name="actuator-console", daemon=True)
        self.act = actuator            # ErrorActuator, or None if disabled / not connected
        self.state = state
        self.serial_lock = serial_lock
        self.manual_until = 0.0        # host time when the last manual move ends

    def run(self):
        if not USE_ACTUATOR:           # with the actuator, main() prints the "Loop running" line
            print_commands()
            print("The loop is paused; type go to start it.")
        while not self.state.quitting():
            try:
                text = input("> ").strip().lower()
            except (EOFError, KeyboardInterrupt):
                return                 # no terminal input; the window keys still work
            if not text:
                continue
            if text == "q":
                self.state.request_quit()
                return
            if text == "go":
                self.go()
            elif text in ("stop", "s"):
                self.stop()
            elif is_manual_command(text):
                self.manual(text)
            else:
                print_commands()

    def no_actuator(self):
        """Print why nothing is sent and return True if there is no actuator."""
        if not USE_ACTUATOR:
            print("  Actuator disabled; nothing is sent.")
            return True
        if self.act is None:
            print("  Actuator not connected; nothing is sent.")
            return True
        return False

    def go(self):
        if self.no_actuator():
            return
        left = self.manual_until + MANUAL_SETTLE_S - time.perf_counter()
        if left > 0:
            print(f"  Manual move still running ({left:.1f} s left); type go again after it "
                  f"(or stop to cut it short).")
            return
        self.state.set_loop_mode("running")
        print(f"  Loop running: the errors are sent every {SEND_INTERVAL_S:.1f} s.")

    def stop(self):
        if self.no_actuator():
            return
        # Pause first: the control thread then cuts a running pulse short and
        # releases serial_lock, so the stop below does not wait for DONE.
        self.state.set_loop_mode("paused")
        try:
            with self.serial_lock:
                if self.state.quitting():
                    return
                self.act.stop()
            now = time.perf_counter()
            self.state.cut_pulses(now)
            self.manual_until = 0.0        # motors are off: "go" may resume at once
            print("  Loop paused, motors stopped.")
            self.state.set_last_reply("STOPPED")
        except ActuatorError as e:
            print(f"  Loop paused. ERROR while stopping: {e}")

    def manual(self, text):
        """Manual move such as "A r2000": pause the loop, start the move, return at once.

        The console stays free while the motor runs, so "stop" still cuts it short.
        """
        if self.no_actuator():
            return
        try:
            moves = parse_manual(text)
        except ValueError as e:
            print(f"  Not sent: {e}.")
            return
        was_running = self.state.loop_running()
        # Pause first: a running control pulse is then cut short and serial_lock freed.
        self.state.set_loop_mode("paused")
        try:
            with self.serial_lock:
                if self.state.quitting():
                    return
                t_start = time.perf_counter()
                replies = self.act.start_manual(moves)
        except ActuatorError as e:
            print(f"  Loop paused. ERROR during the manual move: {e}")
            return
        longest_s = max(m.ms for m in moves) / 1000.0
        self.manual_until = t_start + longest_s
        by_axis = {MOTOR_AXIS[m.motor]: f"{m.direction}{m.ms}" for m in moves}
        command = f"manual x{by_axis.get('x', '-')} y{by_axis.get('y', '-')}"
        for m in moves:                # one band per motor, each with its own end
            axis = MOTOR_AXIS[m.motor]
            self.state.add_manual_pulse(f"manual {axis}{m.direction}{m.ms}",
                                        t_start, t_start + m.ms / 1000.0)
        self.state.set_last_reply(command)
        print(f"  {' | '.join(replies)}   (runs {longest_s:.1f} s; stop cuts it short)")
        if was_running:
            print("  Loop paused for the manual move; type go to resume.")


# ===========================================================================
# Control thread: sends the errors and waits for the pulses
# ===========================================================================

def reply_text(result):
    """Console/overlay text of an ErrorResult, e.g. "OK x e 154 y none ... DONE (157 ms)"."""
    if result.end == "DONE":
        return f"{result.reply} ... DONE ({result.duration_s * 1000:.0f} ms)"
    if result.end == "STOPPED":
        return f"{result.reply} ... STOPPED"
    return result.reply


class ControlThread(threading.Thread):
    """Daemon thread: sends each Step handed over by the camera loop.

    Holds `serial_lock` while talking to the port. While waiting for DONE it
    polls the loop state and the quit flag, so "stop" and quitting cut the
    running pulses short. After DONE it measures x_after / y_after on frame
    N + SETTLE_FRAMES (N = frames processed at DONE) and writes the step row.
    """

    def __init__(self, actuator, state, serial_lock, step_log):
        super().__init__(name="error-control", daemon=True)
        self.act = actuator
        self.state = state
        self.serial_lock = serial_lock
        self.step_log = step_log
        self.steps = queue.Queue()

    def submit(self, step):
        self.steps.put(step)

    def shutdown(self):
        self.steps.put(None)           # wakes the thread up so it can return

    def run(self):
        while True:
            step = self.steps.get()
            if step is None or self.state.quitting():
                return
            self.execute(step)

    def should_abort(self):
        return self.state.quitting() or not self.state.loop_running()

    def execute(self, step):
        pulse_entry = None

        def on_pulse_start(x, y, t_sent):
            nonlocal pulse_entry       # bands in the plots and pulse columns in the per-frame CSV
            pulse_entry = self.state.begin_pulse(pulse_command(x, y), t_sent)

        try:
            with self.serial_lock:
                if self.should_abort():
                    # Paused (or quitting) between the tick and now: send nothing.
                    self.state.finish_step(False)
                    print(f"{step_line(step)}   (not sent)")
                    self.step_log.write(step.host_time, step.t, False, step, False, "not sent")
                    return
                result = self.act.send_errors(step.error_x, step.error_y, on_pulse_start,
                                              self.should_abort)
        except Exception as e:
            # ActuatorError, or e.g. a SerialException if the cable was pulled.
            # send_errors has already tried to stop the motors. Pause the loop so
            # nothing more is sent until the user types "go" again (and the thread
            # keeps running, so step_busy is always cleared).
            if pulse_entry is not None:
                self.state.end_pulse(pulse_entry)
            self.state.set_loop_mode("paused")
            self.state.finish_step(pulse_entry is not None)
            reply = str(e) if str(e).startswith("ERR") else f"ERR {e}"
            self.state.set_last_reply(reply)
            print(f"{step_line(step)}   -> {reply}   (loop paused, type go to continue)")
            self.step_log.write(step.host_time, step.t, True, step, True, reply)
            return

        if pulse_entry is not None:
            self.state.end_pulse(pulse_entry)
        end_count = self.state.finish_step(result.end is not None)
        text = reply_text(result)
        self.state.set_last_reply(text)
        print(f"{step_line(step)}   -> {text}")

        x_after = y_after = None
        if result.end == "DONE":
            # Skip the frame that may have been exposed while moving.
            _, x_after, y_after = self.state.wait_for_frame(end_count + SETTLE_FRAMES, AFTER_TIMEOUT_S)
        reply = result.reply if result.end != "STOPPED" else f"{result.reply} STOPPED"
        self.step_log.write(step.host_time, step.t, True, step, True, reply,
                            result.x, result.y, result.duration_s, x_after, y_after)


def pulse_command(x, y):
    """Pulse label for the plots and the per-frame CSV, e.g. "xe154 yr80" or "xe154 y-"."""
    def axis_text(pulse):
        return "-" if pulse is None else f"{pulse.direction}{pulse.pulse_ms}"
    return f"x{axis_text(x)} y{axis_text(y)}"


def axis_pulse_label(command, axis):
    """The part of a pulse command for one axis ("e154"), or None if it did not move."""
    for part in command.split():
        if part[0] == axis:
            return None if part[1:] == "-" else part[1:]
    return None


def open_actuator():
    """Return a connected ErrorActuator; print an error and exit if that fails.

    Called before the camera is opened, so exiting here needs no cleanup.
    """
    print(f"Opening {COM_PORT} (the Arduino restarts, this takes ~2 s) ...")
    try:
        actuator = ErrorActuator(COM_PORT, BAUD)
    except ActuatorError as e:
        print(f"ERROR: could not connect to the actuator on {COM_PORT} ({e}). "
              f"Close the Serial Monitor or set USE_ACTUATOR = False.")
        sys.exit(1)
    print(f"Actuator connected on {COM_PORT}.")
    return actuator


def close_actuator(actuator, serial_lock):
    """Stop the motors and close the port, after a running command has finished."""
    if actuator is None:
        return
    got_lock = serial_lock.acquire(timeout=SHUTDOWN_WAIT_S)
    if not got_lock:
        print("WARNING: actuator command still running; closing the port anyway.")
    try:
        actuator.close()               # stops the motors, then closes the port
        print("Motors stopped, port closed.")
    except Exception as e:
        print(f"WARNING: could not close the actuator cleanly ({e}).")
    finally:
        if got_lock:
            serial_lock.release()


# ===========================================================================
# Per-frame log
# ===========================================================================

def pulse_at(pulses, t):
    """Command of the pulse running at host time t, or None."""
    for command, t_start, t_end in pulses:
        if t_start <= t and (t_end is None or t <= t_end):
            return command
    return None


class SampleLog:
    """Per-frame CSV, one new file per run; buffered, flushed about every SAMPLE_FLUSH_S."""

    def __init__(self):
        folder = script_relative(SAMPLE_LOG_DIR)
        folder.mkdir(parents=True, exist_ok=True)
        stamp = datetime.now().strftime("%Y-%m-%d_%H-%M-%S")
        self.path = folder / f"samples_{stamp}.csv"
        self.file = open(self.path, "w", newline="", encoding="utf-8")
        self.writer = csv.writer(self.file)
        self.writer.writerow(SAMPLE_CSV_HEADER)
        self.last_flush = time.perf_counter()

    def write(self, host_time_s, camera_time_s, block_id, ref, pulse_command, processing_ms):
        self.writer.writerow([
            f"{host_time_s:.6f}",
            f"{camera_time_s:.6f}",
            block_id,
            format_csv_x(ref.x_ref if ref.found else None),
            format_csv_x(ref.y_ref if ref.found else None),
            ref.area_px,
            0 if pulse_command is None else 1,
            pulse_command or "",
            f"{processing_ms:.3f}",
        ])
        now = time.perf_counter()
        if now - self.last_flush >= SAMPLE_FLUSH_S:
            self.file.flush()
            self.last_flush = now

    def close(self):
        self.file.close()           # also flushes what is still buffered


# ===========================================================================
# Camera windows (only used when SHOW_CAMERA is True)
# ===========================================================================

def show_mask_window(mask, ref, pipeline_line):
    """Binary mask with the pipeline and threshold; the overlay goes on a copy only."""
    mask_display = mask.copy()
    vd.draw_text_lines(mask_display, [
        pipeline_line,
        f"thr = {ref.threshold:.0f} (fixed)   white px = {ref.area_px}",
    ], dim_background=True)
    cv2.imshow(vd.MASK_WINDOW, mask_display)


class VideoRecorder:
    """Records the live window (crop + overlays) to an MP4 file; toggled with 'v'.

    One video frame per processed camera frame, at the camera's measured frame
    rate. Frames skipped by the camera loop (see "skipped" in the plot window)
    are missing from the video, so it then plays slightly faster than real time.
    """

    def __init__(self, video_dir, fps_fallback):
        self.video_dir = Path(video_dir)
        self.fps_fallback = fps_fallback
        self.writer = None
        self.path = None
        self.frames = 0

    @property
    def active(self):
        return self.writer is not None

    def start(self, frame_shape, fps):
        """Open a new file; frame_shape is the (h, w, 3) shape of the live image."""
        self.video_dir.mkdir(parents=True, exist_ok=True)
        stamp = datetime.now().strftime("%Y-%m-%d_%H-%M-%S")
        self.path = self.video_dir / f"video_{stamp}.mp4"
        fps = fps if fps and fps > 0 else self.fps_fallback
        h, w = frame_shape[:2]
        writer = cv2.VideoWriter(str(self.path), cv2.VideoWriter_fourcc(*VIDEO_CODEC), fps, (w, h))
        if not writer.isOpened():
            print(f"ERROR: could not open the video file {self.path} (codec {VIDEO_CODEC}).")
            self.path = None
            return
        self.writer, self.frames = writer, 0
        print(f"Recording video ({fps:.1f} fps, {w} x {h} px): {self.path}")

    def write(self, frame):
        if self.writer is not None:
            self.writer.write(frame)
            self.frames += 1

    def stop(self):
        if self.writer is None:
            return
        self.writer.release()
        self.writer = None
        print(f"Video saved ({self.frames} frames): {self.path}")


def make_live_display(crop, ref, overlay_lines, loop_text, mouse):
    """Cropped BGR copy with markers and text (cvtColor returns a new array, raw stays clean)."""
    display = cv2.cvtColor(crop, cv2.COLOR_GRAY2BGR)
    vd.draw_laser_reference(display, ref)
    draw_target_cross(display)         # before the text overlay, so the text stays on top
    if ref.found:
        ref_lines = [
            f"x_ref = {ref.x_ref:.2f} px   y_ref = {ref.y_ref:.2f} px   area = {ref.area_px} px",
        ]
    else:
        ref_lines = [f"no laser found (no pixel above threshold {lv.THRESHOLD})"]
    ref_lines.append(f"target = ({TARGET_X_PX:.1f}, {TARGET_Y_PX:.1f}) px")
    ref_lines.append(format_error(ref))
    vd.draw_text_lines(display, overlay_lines + ref_lines + [loop_text])
    pos = mouse.position(display.shape)
    if pos is not None:
        # Report full-frame coordinates, not crop-window coordinates.
        vd.draw_text_bottom_right(display, f"x: {pos[0] + lv.CROP_X0}  y: {pos[1] + lv.CROP_Y0}")
    return display


def draw_rec_marker(display):
    """Red dot + "REC" in the top-right corner (on screen only, not in the video)."""
    w = display.shape[1]
    cv2.circle(display, (w - 70, 25), 9, (0, 0, 255), -1, cv2.LINE_AA)
    vd.put_outlined_text(display, "REC", (w - 55, 33))


def draw_target_cross(display):
    """Magenta crosshair at (TARGET_X_PX, TARGET_Y_PX) over the full crop.

    Same as the lines in vision_display.draw_laser_reference: 4 fractional bits
    (shift=4), so the sub-pixel target is not rounded to a whole pixel.
    """
    shift, scale = 4, 16
    h, w = display.shape[:2]
    x = round((TARGET_X_PX - lv.CROP_X0) * scale)
    y = round((TARGET_Y_PX - lv.CROP_Y0) * scale)
    cv2.line(display, (x, 0), (x, (h - 1) * scale), C_TARGET, 1, cv2.LINE_AA, shift)
    cv2.line(display, (0, y), ((w - 1) * scale, y), C_TARGET, 1, cv2.LINE_AA, shift)


def format_error(ref):
    """Overlay line with error_x and error_y, or "error = --" when no laser was found."""
    if not ref.found:
        return "error = --"
    return f"error x = {TARGET_X_PX - ref.x_ref:.2f} px   y = {TARGET_Y_PX - ref.y_ref:.2f} px"


# ===========================================================================
# x_ref / y_ref plots with target line
# ===========================================================================

def draw_ref_plot(samples, pulses, axis, target, now, diag_text, window_s, size, min_span,
                  readout=None):
    """vision_display.draw_xref_plot for one axis plus a horizontal target line.

    samples: (host time, value or None) of this axis; axis: "x" or "y" (the
    label, and which part of each pulse command is shown as a band); target:
    TARGET_X_PX or TARGET_Y_PX. Differences from the original: the target is
    included in the y-axis range (so the target line is always visible), the
    target line is drawn after the grid, before the data, and only pulses that
    moved this axis are shown.
    """
    shift, scale = 4, 16
    w, h = size
    img = np.full((h, w, 3), vd.C_BG, dtype=np.uint8)
    x0, x1 = vd.P_LEFT, w - vd.P_RIGHT         # left / right of the plot area
    y0, y1 = vd.P_TOP, h - vd.P_BOTTOM         # top / bottom of the plot area
    t_min = now - window_s
    font = cv2.FONT_HERSHEY_SIMPLEX

    # No upper limit: the newest frame can map up to ~exposure/2 after "now" (the
    # offset includes the exposure), it is then drawn just right of the plot area.
    visible = [(t, x) for t, x in samples if t >= t_min]
    lo, hi = vd.y_axis_range([x for _, x in visible if x is not None] + [target], min_span)

    def px_x(t):
        return x0 + (t - t_min) / window_s * (x1 - x0)

    def px_y(v):
        return y1 - (v - lo) / (hi - lo) * (y1 - y0)

    # Pulse bands first, so the grid and the data are drawn on top.
    for command, t_start, t_end in pulses:
        label = axis_pulse_label(command, axis)
        t_end = now if t_end is None else t_end
        if label is None or t_end < t_min or t_start > now:
            continue
        xa = int(round(px_x(max(t_start, t_min))))
        xb = max(xa + 1, int(round(px_x(min(t_end, now)))))   # at least 2 px wide
        cv2.rectangle(img, (xa, y0), (xb, y1), vd.C_PULSE_BAND, -1)
        cv2.putText(img, label, (xa + 3, y0 + 14), font, 0.45, vd.C_PULSE_TEXT, 1, cv2.LINE_AA)

    # Vertical grid + x labels (s relative to now)
    t_step = vd.nice_step(window_s, 10)
    k = 0
    while k * t_step <= window_s + 1e-9:
        x = int(round(px_x(now - k * t_step)))
        cv2.line(img, (x, y0), (x, y1), vd.C_GRID, 1)
        label = f"{-k * t_step:g}"
        (tw, _), _ = cv2.getTextSize(label, font, 0.45, 1)
        cv2.putText(img, label, (x - tw // 2, y1 + 18), font, 0.45, vd.C_TEXT, 1, cv2.LINE_AA)
        k += 1

    # Horizontal grid + y labels (full-frame px)
    y_step = vd.nice_step(hi - lo, 5)
    decimals = max(0, -math.floor(math.log10(y_step)))
    v = math.ceil(lo / y_step) * y_step
    while v <= hi:
        y = int(round(px_y(v)))
        cv2.line(img, (x0, y), (x1, y), vd.C_GRID, 1)
        label = f"{v:.{decimals}f}"
        (tw, _), _ = cv2.getTextSize(label, font, 0.45, 1)
        cv2.putText(img, label, (x0 - 8 - tw, y + 5), font, 0.45, vd.C_TEXT, 1, cv2.LINE_AA)
        v += y_step

    # Axes and labels
    cv2.line(img, (x0, y0), (x0, y1), vd.C_AXIS, 1)
    cv2.line(img, (x0, y1), (x1, y1), vd.C_AXIS, 1)
    cv2.putText(img, "time relative to now [s]", ((x0 + x1) // 2 - 95, y1 + 38),
                font, 0.5, vd.C_TEXT, 1, cv2.LINE_AA)
    y_label = f"{axis}_ref [px]" if readout is None else f"{axis}_ref [px]   {readout}"
    cv2.putText(img, y_label, (8, 22), font, 0.5, vd.C_TEXT, 1, cv2.LINE_AA)

    # Target line (after the grid, before the data), labelled at its right end.
    y_target = round(px_y(target) * scale)
    cv2.line(img, (x0 * scale, y_target), (x1 * scale, y_target), C_TARGET, 1, cv2.LINE_AA, shift)
    (tw, _), _ = cv2.getTextSize("target", font, 0.45, 1)
    cv2.putText(img, "target", (x1 - tw - 4, int(round(px_y(target))) - 5),
                font, 0.45, C_TARGET, 1, cv2.LINE_AA)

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
            cv2.polylines(img, [np.array(seg, dtype=np.int32)], False, vd.C_TRACE, 1, cv2.LINE_AA, shift)
        for point in seg:
            cv2.circle(img, point, 2 * scale, vd.C_TRACE, -1, cv2.LINE_AA, shift)
    if not segments:
        cv2.putText(img, "no laser found", ((x0 + x1) // 2 - 60, (y0 + y1) // 2),
                    font, 0.6, vd.C_TEXT, 1, cv2.LINE_AA)

    # Diagnostics in the top-right corner
    if diag_text:
        (tw, _), _ = cv2.getTextSize(diag_text, font, 0.45, 1)
        cv2.putText(img, diag_text, (x1 - tw, 22), font, 0.45, vd.C_TEXT, 1, cv2.LINE_AA)
    return img


def draw_plots(samples, pulses, now, diag_text, ref):
    """x_ref plot (left, with the diagnostics) and y_ref plot (right) side by side.

    samples: (host time, x_ref or None, y_ref or None). Without the live window
    (SHOW_CAMERA = False) the current values are shown next to the axis labels.
    """
    x_samples = [(t, x) for t, x, _ in samples]
    y_samples = [(t, y) for t, _, y in samples]
    x_plot = draw_ref_plot(x_samples, pulses, "x", TARGET_X_PX, now, diag_text, PLOT_WINDOW_S,
                           PLOT_SIZE, PLOT_MIN_SPAN_PX,
                           readout=None if SHOW_CAMERA else plot_readout(ref, "x"))
    y_plot = draw_ref_plot(y_samples, pulses, "y", TARGET_Y_PX, now, "", PLOT_WINDOW_S,
                           PLOT_SIZE, PLOT_MIN_SPAN_PX,
                           readout=None if SHOW_CAMERA else plot_readout(ref, "y"))
    return np.hstack([x_plot, y_plot])


def plot_readout(ref, axis):
    """Current x_ref or y_ref for its plot when the live window is hidden."""
    if not ref.found:
        return "= no laser"
    if axis == "x":
        return f"= {ref.x_ref:.2f}   area {ref.area_px}"
    return f"= {ref.y_ref:.2f}"


# ===========================================================================
# Main program
# ===========================================================================

def validate_target_settings():
    """Raise ValueError naming the setting if a target or SEND_INTERVAL_S is invalid."""
    if not lv.CROP_X0 <= TARGET_X_PX < lv.CROP_X1:
        raise ValueError(f"TARGET_X_PX = {TARGET_X_PX} must lie inside the crop "
                         f"({lv.CROP_X0} <= TARGET_X_PX < {lv.CROP_X1}).")
    if not lv.CROP_Y0 <= TARGET_Y_PX < lv.CROP_Y1:
        raise ValueError(f"TARGET_Y_PX = {TARGET_Y_PX} must lie inside the crop "
                         f"({lv.CROP_Y0} <= TARGET_Y_PX < {lv.CROP_Y1}).")
    if not SEND_INTERVAL_S > 0:
        raise ValueError(f"SEND_INTERVAL_S = {SEND_INTERVAL_S} must be > 0.")


def handle_tick(host_time, t, ref, state, control, step_log):
    """One tick of the loop: print the errors and send them (via the control thread) if allowed."""
    if not ref.found:
        print(f"t = {t:.1f} s   no laser found")
        step_log.write(host_time, t, state.loop_running(), None, False, "no laser")
        return

    step = Step(host_time, t, ref.x_ref, ref.y_ref,
                TARGET_X_PX - ref.x_ref, TARGET_Y_PX - ref.y_ref)
    decision = state.try_start_step()
    if decision == "send":
        control.submit(step)           # the control thread prints and logs this tick
    elif decision == "skipped":
        print(f"t = {t:.1f} s   skipped (settling)")
        step_log.write(host_time, t, True, step, False, "skipped")
    else:                              # loop paused or actuator disabled
        print(f"{step_line(step)}   (not sent)")
        step_log.write(host_time, t, False, step, False, "not sent")


def main():
    try:
        lv.validate_settings()         # before the camera and the port are opened
        validate_target_settings()
    except ValueError as e:
        print(f"ERROR: {e}")
        sys.exit(1)
    if SEND_INTERVAL_S < MIN_SEND_INTERVAL_S:
        print(f"WARNING: SEND_INTERVAL_S = {SEND_INTERVAL_S} s is below {MIN_SEND_INTERVAL_S} s "
              f"(longest pulse 500 ms + settling); many ticks will be skipped.")

    device = cam.find_device_by_serial(CAMERA_SERIAL)
    if device is None:
        sys.exit(1)

    state = SharedState()
    if USE_ACTUATOR:
        actuator = open_actuator()     # exits if the Arduino does not answer
        state.set_loop_mode("running")         # errors are sent from the first tick on
    else:
        actuator = None                # never open the port: that would reset the Arduino
        print("Actuator disabled (USE_ACTUATOR = False); serial port not opened.")
    serial_lock = threading.Lock()     # held by whoever talks to the port
    console = ActuatorConsole(actuator, state, serial_lock)

    camera = None
    sample_log = None
    step_log = None
    control = None
    recorder = VideoRecorder(VIDEO_DIR, VIDEO_FPS_FALLBACK)
    try:
        camera = pylon.InstantCamera(pylon.TlFactory.GetInstance().CreateDevice(device))
        camera.Open()
        print(f"Connected to {camera.GetDeviceInfo().GetModelName()} "
              f"(serial {camera.GetDeviceInfo().GetSerialNumber()})")
        exposure_us, gain_value = cam.setup_camera(camera, EXPOSURE_US, GAIN)
        timing = cam.FrameTiming(cam.read_timing_info(camera), exposure_us,
                                 OFFSET_FRAMES, FPS_WINDOW_S, TIMING_FRAMES)
        print(f"Images will be saved to: {SAVE_DIR}")
        sample_log = SampleLog()
        print(f"Per-frame log: {sample_log.path}")
        step_log = StepLog()
        print(f"Step log: {step_log.path}")
        control = ControlThread(actuator, state, serial_lock, step_log)
        samples = deque()              # (host time of mid-exposure, x_ref, y_ref; None without a
                                       # laser), for the plots

        vd.setup_windows(vd.crop_window_size(LIVE_WINDOW_SIZE[1]), SHOW_CAMERA)
        mouse = vd.MouseTracker()
        if SHOW_CAMERA:
            cv2.setMouseCallback(vd.WINDOW_NAME, mouse.on_mouse)

        overlay_lines = [
            f"Exposure: {exposure_us:.0f} us  (fixed)",
            f"Gain:     {gain_value:.1f}  (fixed)",
            f"ROI x {lv.CROP_X0}-{lv.CROP_X1}, y {lv.CROP_Y0}-{lv.CROP_Y1}",
            "s = save (full frame)   v = video on/off   q = quit",
        ]
        mask_pipeline_line = (f"Gaussian {lv.BLUR_KSIZE_X} x {lv.BLUR_KSIZE_Y} -> "
                              f"threshold {lv.THRESHOLD}")
        save_tag = f"exp{exposure_us:.0f}us_gain{gain_value:.1f}"

        camera.StartGrabbing(pylon.GrabStrategy_LatestImageOnly)
        grab_start = time.perf_counter()
        next_tick = grab_start + SEND_INTERVAL_S
        print(f"Target: x = {TARGET_X_PX:.1f} px, y = {TARGET_Y_PX:.1f} px, errors printed "
              f"(and sent while the loop runs) every {SEND_INTERVAL_S:.1f} s "
              f"(error = target - x_ref / y_ref)")
        print(f"Crop: x {lv.CROP_X0}-{lv.CROP_X1}, y {lv.CROP_Y0}-{lv.CROP_Y1} "
              f"({lv.CROP_W} x {lv.CROP_H} px); saves keep the full frame.")
        print(f"Processing: Gaussian {lv.BLUR_KSIZE_X} x {lv.BLUR_KSIZE_Y} px (sigma from kernel size) "
              f"-> fixed threshold {lv.THRESHOLD}.")
        print("Laser reference: centroid of all white mask pixels (no size limit).")
        print(f"Camera view: {'shown' if SHOW_CAMERA else 'hidden (SHOW_CAMERA = False)'}.")
        print("Running. Press 's' to save, 'v' to start/stop a video, 'q' to quit "
              "(any program window focused).")
        print(f"Videos will be saved to: {VIDEO_DIR}")
        start_recording = RECORD_ON_START
        if USE_ACTUATOR:
            print(f"Loop running: errors sent every {SEND_INTERVAL_S:.1f} s. "
                  f"Type stop (or s) to pause, go to resume, q to quit.")
        control.start()
        console.start()

        crop_checked = False
        while camera.IsGrabbing():
            grab = camera.RetrieveResult(5000, pylon.TimeoutHandling_ThrowException)
            host_receive_s = time.perf_counter()
            if grab.GrabSucceeded():
                block_id = timing.frame_number(grab)
                camera_time_s, frame_time = timing.add_frame(host_receive_s, grab.TimeStamp, block_id)
                raw = grab.Array.copy()        # clean full frame, kept for saving

                if not crop_checked:
                    if not lv.crop_fits(raw.shape):
                        frame_h, frame_w = raw.shape[:2]
                        print(f"ERROR: crop region x {lv.CROP_X0}-{lv.CROP_X1}, "
                              f"y {lv.CROP_Y0}-{lv.CROP_Y1} does not fit inside the "
                              f"{frame_w} x {frame_h} px frame. "
                              f"Edit CROP_X0/CROP_Y0/CROP_X1/CROP_Y1 in laser_vision.py.")
                        grab.Release()
                        sys.exit(1)            # finally below closes everything
                    crop_checked = True

                # Processing on clean data (crop is a view of raw; nothing is drawn on it).
                t_proc = time.perf_counter()
                crop, _, mask, ref = lv.process_frame(raw)
                processing_ms = (time.perf_counter() - t_proc) * 1000
                timing.processing_ms.append(processing_ms)
                loop_text, quit_requested = state.publish_frame(ref)

                # Per-frame log and plot data (the pulses come from the control thread).
                now = time.perf_counter()
                pulses = state.recent_pulses(now - PLOT_WINDOW_S)
                sample_log.write(host_receive_s, camera_time_s, block_id, ref,
                                 pulse_at(pulses, frame_time), processing_ms)
                samples.append((frame_time, ref.x_ref if ref.found else None,
                                ref.y_ref if ref.found else None))
                while samples and samples[0][0] < now - PLOT_WINDOW_S:
                    samples.popleft()

                # One tick every SEND_INTERVAL_S. If the loop fell behind by more
                # than one interval, continue from now instead of a burst of ticks.
                if now >= next_tick:
                    handle_tick(now, now - grab_start, ref, state, control, step_log)
                    next_tick += SEND_INTERVAL_S
                    if next_tick <= now:
                        next_tick = now + SEND_INTERVAL_S

                if SHOW_CAMERA:
                    show_mask_window(mask, ref, mask_pipeline_line)
                if SHOW_CAMERA or recorder.active or start_recording:
                    live = make_live_display(crop, ref, overlay_lines, loop_text, mouse)
                    if start_recording:
                        recorder.start(live.shape, timing.measured_fps())
                        start_recording = False
                    recorder.write(live)       # before the REC marker: not in the video
                    if SHOW_CAMERA:
                        if recorder.active:
                            draw_rec_marker(live)
                        cv2.imshow(vd.WINDOW_NAME, live)
                cv2.imshow(vd.PLOT_WINDOW, draw_plots(samples, pulses, now, timing.summary(), ref))

                key = cv2.waitKey(1) & 0xFF
                timing.loop_ms.append((time.perf_counter() - host_receive_s) * 1000)
                if key == ord('s'):
                    vd.save_frame(raw, save_tag, SAVE_DIR)
                elif key == ord('v'):
                    if recorder.active:
                        recorder.stop()
                    else:
                        start_recording = True   # opened with the next frame's size
                elif key == ord('q') or quit_requested:
                    grab.Release()
                    break
            grab.Release()
    finally:
        state.request_quit()           # console and control threads stop using the port
        if control is not None:
            control.shutdown()
        close_actuator(actuator, serial_lock)
        if control is not None and control.is_alive():
            control.join(timeout=SHUTDOWN_WAIT_S)   # its last step row, before the log closes
        if camera is not None:
            try:
                if camera.IsGrabbing():
                    camera.StopGrabbing()
                if camera.IsOpen():
                    camera.Close()
            except Exception as e:
                print(f"WARNING: could not close the camera cleanly ({e}).")
        if sample_log is not None:
            sample_log.close()
            print(f"Per-frame log closed: {sample_log.path}")
        if step_log is not None:
            step_log.close()
            print(f"Step log closed: {step_log.path}")
        recorder.stop()                # finishes the MP4 so it stays playable
        cv2.destroyAllWindows()
        print("Camera closed.")


if __name__ == "__main__":
    main()

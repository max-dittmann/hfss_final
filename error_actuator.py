"""
Python interface to the two linear actuators (Actuonix P16-S) on an Arduino Uno
with the Motor Shield Rev3, running error_and_steering_actuator.ino.

The Arduino turns the x and y pixel errors into one pulse per axis (direction
from the sign, length from the size, see the header of error_and_steering_actuator.ino);
both pulses start together. This module sends the errors and waits for the
replies, so the caller knows exactly when both motors have stopped.

Protocol (one line each way):
    send  "<error_x> <error_y>"  (pixels, sent with 2 decimals)
              -> "OK x <dir> <ms> y <dir> <ms>", "none" instead of "<dir> <ms>"
                 for an axis inside its deadband, e.g. "OK x r 154 y none";
                 then "DONE" when all pulses have ended
              -> "OK x none y none" when both are inside the deadband
                 (no DONE follows)
    send  "s"  -> "STOPPED" (both motors)
    any rejected line -> "ERR <reason>"
    Manual moves (motor_hold commands; A = x motor, B = y motor):
    send  "A e2000 255"            -> "A Extending 2000 ms @ 255", later "A DONE"
    send  "A e500 255, B r300 255" -> one "Extending/Retracting" line per motor
    start_manual() returns after those start lines; the moves then run on their
    own (the "A DONE" lines are dropped by the next command).

Usage:
    from error_actuator import ErrorActuator

    with ErrorActuator("COM10") as act:
        result = act.send_errors(-12.34, 5.6)     # returns when the pulses are DONE
        print(result.reply, result.x, result.y, result.duration_s)
    # leaving the "with" block always stops the motors and closes the port

Requires: pyserial
"""

from collections import namedtuple
import math
import re
import time

import serial

READY_TIMEOUT_S = 5.0       # opening the port resets the Uno; wait this long for READY
REPLY_TIMEOUT_S = 1.0       # time to wait for OK / STOPPED
DONE_MARGIN_S = 1.0         # extra time allowed beyond the longest pulse for DONE
ABORT_POLL_S = 0.05         # while waiting for DONE, check the abort callback this often
MAX_MANUAL_MS = 30000       # same limit as MAX_MANUAL_MS in error_and_steering_actuator.ino
MOTOR_AXIS = {"A": "x", "B": "y"}   # manual motor letter -> image axis (pins as in the sketch)


class ActuatorError(RuntimeError):
    """The Arduino rejected a line, sent something unexpected, or did not answer in time."""


# One axis' pulse: direction 'e' or 'r', pulse_ms as reported by the Arduino.
AxisPulse = namedtuple("AxisPulse", "direction pulse_ms")

# reply:      the OK line, e.g. "OK x r 154 y none"
# x, y:       AxisPulse of each axis, or None for "none" (inside the deadband)
# duration_s: host time from sending the errors until DONE, or None
#             (no pulse, or the pulses were stopped early)
# end:        "DONE", "STOPPED" (aborted with "s"), or None if no axis moved
ErrorResult = namedtuple("ErrorResult", "reply x y duration_s end")

# One manual move: motor 'A' / 'B', direction 'e' / 'r', duration in ms, PWM 0-255.
ManualMove = namedtuple("ManualMove", "motor direction ms pwm")

_MANUAL_PART = re.compile(r"^\s*([ab])\s*([er])\s*(\d+)(?:\s+(\d+))?\s*$", re.IGNORECASE)


def is_manual_command(text):
    """True if the line is meant as a manual move (starts with the motor letter A or B)."""
    text = text.strip()
    return bool(text) and text[0].upper() in MOTOR_AXIS


def parse_manual(text):
    """List of ManualMove for e.g. "A r2000", "b e500 200" or "A e500, B r300".

    Raises ValueError with a readable reason for anything else.
    """
    parts = text.split(",")
    if len(parts) > 2:
        raise ValueError("at most two moves (one per motor), separated by a comma")
    moves = []
    for part in parts:
        m = _MANUAL_PART.match(part)
        if m is None:
            raise ValueError(f"'{part.strip()}' is not a move like 'A r2000' or 'B e500 200'")
        ms = int(m.group(3))
        pwm = 255 if m.group(4) is None else min(int(m.group(4)), 255)
        if not 0 < ms <= MAX_MANUAL_MS:
            raise ValueError(f"duration must be 1-{MAX_MANUAL_MS} ms, got {ms}")
        moves.append(ManualMove(m.group(1).upper(), m.group(2).lower(), ms, pwm))
    if len(moves) == 2 and moves[0].motor == moves[1].motor:
        raise ValueError("the same motor twice")
    return moves


class ErrorActuator:
    """Send x / y pixel errors to the Arduino and wait for the resulting pulses to finish."""

    def __init__(self, port, baud=9600, verbose=False):
        self.port = port
        self.verbose = verbose
        self._partial = b""                    # start of a line not yet ended by "\n"
        try:
            self.ser = serial.Serial(port, baud, timeout=0.05)
        except serial.SerialException as e:
            raise ActuatorError(
                f"Could not open {port} ({e}). Is the Arduino IDE Serial Monitor "
                f"still open? Only one program can use the port at a time."
            ) from e

        # Opening the port normally resets the Uno, which then prints READY.
        try:
            self._wait_for("READY", READY_TIMEOUT_S)
        except ActuatorError:
            # Some setups do not reset on open; check the Arduino answers anyway
            # ("s" is the only harmless command; the motors are off afterwards).
            self.stop()
        self._log(f"connected on {port}")

    # ---- Public methods ---------------------------------------------------

    def send_errors(self, error_x, error_y, on_pulse_start=None, abort=None):
        """
        Send the x and y pixel errors and wait until the resulting pulses have ended.

        on_pulse_start(x, y, t_sent): optional, called right after an OK reply that
            started at least one pulse (x, y: AxisPulse or None; t_sent =
            time.perf_counter() when the errors were sent), e.g. to show the
            pulse while it runs.
        abort(): optional, polled while waiting for DONE; when it returns True the
            motors are stopped with "s" and the result has end = "STOPPED".
        Returns an ErrorResult. Raises ActuatorError on ERR, an unexpected line
        or a timeout (the motors are stopped first), ValueError for a non-finite error.
        """
        error_x, error_y = float(error_x), float(error_y)
        if not (math.isfinite(error_x) and math.isfinite(error_y)):
            raise ValueError(f"Errors ({error_x}, {error_y}) are not finite numbers.")

        try:
            self._reset_input()                    # drop any stale replies
            t_sent = time.perf_counter()
            self._send(f"{error_x:.2f} {error_y:.2f}")
            reply = self._read_strict(REPLY_TIMEOUT_S, "OK")
            x, y = parse_ok(reply)
            if x is None and y is None:
                return ErrorResult(reply, None, None, None, None)
            if on_pulse_start is not None:
                on_pulse_start(x, y, t_sent)
            longest_ms = max(p.pulse_ms for p in (x, y) if p is not None)
            end = self._wait_done(longest_ms / 1000.0 + DONE_MARGIN_S, abort)
        except Exception:
            self._safe_stop()                      # never leave a motor running
            raise
        if end == "STOPPED":
            return ErrorResult(reply, x, y, None, end)
        return ErrorResult(reply, x, y, time.perf_counter() - t_sent, end)

    def start_manual(self, moves):
        """Start manual moves (list of ManualMove); return the Arduino's start lines.

        Returns right after "A Extending 2000 ms @ 255" (one line per motor), so the
        caller is free while the motors run. Raises ActuatorError on ERR, an
        unexpected line or a timeout (the motors are stopped first).
        """
        line = ", ".join(f"{m.motor} {m.direction}{m.ms} {m.pwm}" for m in moves)
        try:
            self._reset_input()
            self._send(line)
            replies = []
            for _ in moves:
                reply = self._read_strict(REPLY_TIMEOUT_S, "")
                parts = reply.split()
                if (len(parts) < 2 or parts[0] not in MOTOR_AXIS
                        or parts[1] not in ("Extending", "Retracting")):
                    raise ActuatorError(f"Unexpected reply from the Arduino: '{reply}' (is the "
                                        f"error_and_steering_actuator.ino with manual moves uploaded?).")
                replies.append(reply)
        except Exception:
            self._safe_stop()
            raise
        return replies

    def stop(self):
        """Stop both motors immediately."""
        self._reset_input()
        self._send("s")
        self._wait_for("STOPPED", REPLY_TIMEOUT_S)

    def close(self):
        """Stop the motors and close the serial port."""
        if self.ser.is_open:
            self._safe_stop()
            self.ser.close()
            self._log("port closed")

    def __enter__(self):
        return self

    def __exit__(self, exc_type, exc, tb):
        self.close()

    # ---- Internals --------------------------------------------------------

    def _send(self, text):
        self._log(f"-> {text}")
        self.ser.write((text + "\n").encode("ascii"))
        self.ser.flush()

    def _reset_input(self):
        self.ser.reset_input_buffer()
        self._partial = b""

    def _readline(self, deadline):
        """Return one reply line, or None if the deadline passes first.

        A line that is only partly received at the deadline is kept in
        self._partial and completed by the next call, so it is never lost.
        """
        while time.perf_counter() < deadline:
            chunk = self.ser.readline()            # returns after a line or 50 ms
            if chunk:
                self._partial += chunk
                if self._partial.endswith(b"\n"):
                    line = self._partial.decode("ascii", errors="replace").strip()
                    self._partial = b""
                    if line:
                        self._log(f"<- {line}")
                        return line
        return None

    def _wait_for(self, expected, timeout_s):
        """Read lines until one starts with `expected`. ERR lines raise immediately."""
        deadline = time.perf_counter() + timeout_s
        while True:
            line = self._readline(deadline)
            if line is None:
                raise ActuatorError(f"No '{expected}' from the Arduino within {timeout_s:.1f} s.")
            if line.startswith("ERR"):
                raise ActuatorError(line)
            if line.startswith(expected):
                return line
            # Any other line (e.g. a late DONE) is ignored.

    def _read_strict(self, timeout_s, expected):
        """Read the next line; it must start with `expected` (ERR or anything else raises)."""
        line = self._readline(time.perf_counter() + timeout_s)
        if line is None:
            raise ActuatorError(f"No '{expected}' from the Arduino within {timeout_s:.1f} s.")
        if line.startswith("ERR"):
            raise ActuatorError(line)
        if not line.startswith(expected):
            raise ActuatorError(f"Unexpected reply from the Arduino: '{line}' (expected '{expected}').")
        return line

    def _wait_done(self, timeout_s, abort):
        """Wait for DONE; return "DONE", or "STOPPED" if abort() asked to stop first."""
        deadline = time.perf_counter() + timeout_s
        while True:
            if abort is not None and abort():
                self.stop()
                return "STOPPED"
            now = time.perf_counter()
            if now >= deadline:
                raise ActuatorError(f"No 'DONE' from the Arduino within {timeout_s:.1f} s.")
            line = self._readline(min(deadline, now + ABORT_POLL_S))
            if line is None:
                continue
            if line.startswith("ERR"):
                raise ActuatorError(line)
            if line == "DONE":
                return "DONE"
            raise ActuatorError(f"Unexpected reply from the Arduino: '{line}' (expected 'DONE').")

    def _safe_stop(self):
        """Try to stop the motors; never raise (used during error handling)."""
        try:
            self.stop()
        except Exception as e:
            print(f"WARNING: could not confirm the motors stopped ({e}).")

    def _log(self, text):
        if self.verbose:
            print(f"  [actuator] {text}")


def parse_ok(line):
    """(x, y) AxisPulse or None each, for e.g. "OK x r 154 y none".

    Raises ActuatorError for anything else, e.g. the single-axis reply "OK r 154"
    of the old sketch.
    """
    parts = line.split()
    if len(parts) < 2 or parts[0] != "OK" or parts[1] != "x":
        raise ActuatorError(f"Unexpected reply from the Arduino: '{line}' "
                            f"(is the two-axis error_and_steering_actuator.ino uploaded?).")
    pulses = {}
    i = 1
    while i < len(parts):
        axis = parts[i]
        if axis not in ("x", "y") or axis in pulses or i + 1 >= len(parts):
            break
        if parts[i + 1] == "none":
            pulses[axis] = None
            i += 2
        elif (parts[i + 1] in ("e", "r") and i + 2 < len(parts) and parts[i + 2].isdigit()):
            pulses[axis] = AxisPulse(parts[i + 1], int(parts[i + 2]))
            i += 3
        else:
            break
    if i != len(parts) or set(pulses) != {"x", "y"}:
        raise ActuatorError(f"Unexpected reply from the Arduino: '{line}'.")
    return pulses["x"], pulses["y"]

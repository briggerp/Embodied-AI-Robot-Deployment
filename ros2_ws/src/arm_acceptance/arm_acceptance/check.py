"""Checks a log against one of the acceptance criteria in docs/customer_brief.md.

Every log is a CSV file with a header line. `check --help` lists the columns.
"""

import argparse
import sys

import numpy as np

JOINTS = range(1, 8)
STOPPED = 2


class BadLog(Exception):
    """The log cannot be used for this check."""


def columns(log, *names):
    missing = [name for name in names if name not in log.dtype.names]
    if missing:
        raise BadLog(f"missing columns: {', '.join(missing)}")
    values = np.column_stack([log[name] for name in names])
    if not np.isfinite(values).all():
        raise BadLog("some values are missing or not numbers")
    return values


def joints(log, name):
    return columns(log, *(f"{name}_{joint}" for joint in JOINTS))


def rms(values):
    return np.sqrt(np.mean(values**2, axis=0))


def check_timing(log):
    planned, actual = columns(log, "planned_s", "actual_s").T
    if len(planned) < 2:
        raise BadLog("too short")
    duration = planned[-1] - planned[0]
    rate = (len(planned) - 1) / duration
    share = np.mean(np.abs(actual - planned) <= 0.001)
    passed = share >= 0.99 and duration >= 599.9 and abs(rate - 500) < 1
    return passed, (
        f"{share:.2%} of cycles within 1 ms (at least 99%), "
        f"{duration:.0f} s (at least 600) at {rate:.0f} Hz (500)"
    )


def check_stop(log):
    mode = columns(log, "mode")[:, 0]
    position = joints(log, "position")
    stopped = np.flatnonzero(mode == STOPPED)
    if len(stopped) == 0:
        return False, "the arm never stopped"
    after = slice(stopped[0], None)
    if (mode[after] != STOPPED).any():
        return False, "the arm left the stopped mode by itself"
    if stopped[0] + 500 > len(mode):
        raise BadLog("needs at least 500 state packets after the stop")
    moved = np.ptp(position[after], axis=0).max()
    return moved < 0.002, f"largest movement after the stop {moved:.4f} rad (below 0.002)"


def check_tracking(log):
    error = rms(joints(log, "position") - joints(log, "target"))
    worst = int(error.argmax())
    return error[worst] <= 0.02, (
        f"largest error {error[worst]:.4f} rad, at joint {worst + 1} (at most 0.02)"
    )


def check_prediction(log):
    measured = joints(log, "measured")
    before = rms((joints(log, "uncalibrated") - measured).ravel())
    after = rms((joints(log, "calibrated") - measured).ravel())
    if before == 0:
        raise BadLog("the uncalibrated simulation has no error, so there is nothing to compare")
    return after <= 0.5 * before, (
        f"error {before:.4f} rad before and {after:.4f} rad after calibration, "
        f"ratio {after / before:.2f} (at most 0.5)"
    )


def check_placement(log):
    error = columns(log, "trial", "error_m")[:, 1]
    if len(np.unique(log["trial"])) != 100 or len(error) != 100:
        raise BadLog("needs exactly 100 different trials")
    placed = int((error <= 0.02).sum())
    return placed >= 90, f"{placed} of 100 parcels within 2 cm (at least 90)"


CHECKS = {
    "timing": (check_timing, 1, "planned_s, actual_s: start of each driver cycle"),
    "stop": (check_stop, 2, "mode, position_1..7: every state packet"),
    "tracking": (check_tracking, 3, "target_1..7, position_1..7"),
    "prediction": (check_prediction, 4, "measured_1..7, uncalibrated_1..7, calibrated_1..7"),
    "placement": (check_placement, 5, "trial, error_m: distance from parcel to target"),
}


def main():
    parser = argparse.ArgumentParser(
        description="Check a CSV log against an acceptance criterion.",
        epilog="columns: " + "; ".join(f"{n}: {c[2]}" for n, c in CHECKS.items()),
    )
    parser.add_argument("name", choices=CHECKS)
    parser.add_argument("file")
    arguments = parser.parse_args()

    check, criterion, _ = CHECKS[arguments.name]
    try:
        log = np.atleast_1d(np.genfromtxt(arguments.file, delimiter=",", names=True))
        if log.dtype.names is None:
            raise BadLog("no header line")
        passed, detail = check(log)
    except (BadLog, OSError, ValueError) as error:
        sys.exit(f"Cannot check {arguments.file}: {error}")
    print(f"Criterion {criterion} {'PASSED' if passed else 'FAILED'}: {detail}")
    sys.exit(0 if passed else 1)


if __name__ == "__main__":
    main()

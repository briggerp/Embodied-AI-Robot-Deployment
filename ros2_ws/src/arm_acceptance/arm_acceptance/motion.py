"""Joint motions for the acceptance tests.

"tracking" is the reference motion of criterion 3. "validation" is the motion that
criterion 4 predicts, so do not use it for calibration.
"""

import argparse

import numpy as np

HOME = np.array([0, 0, 0, -1.57079, 0, 1.57079, -0.7853])
RATE = 500  # Hz
DURATION = 20.0  # s

# Per joint: size of each sine wave in rad, then its frequency in Hz.
MOTIONS = {
    "tracking": (
        [[0.5, 0.1], [0.25, 0.08], [0.3, 0.1], [0.3, 0.08], [0.4, 0.15], [0.3, 0.1], [0.5, 0.2]],
        [[0.10, 0.35], [0.15, 0.40], [0.10, 0.45], [0.15, 0.35], [0.20, 0.50], [0.15, 0.40],
         [0.20, 0.50]],
    ),
    "validation": (
        [[0.4, 0.15], [0.2, 0.1], [0.35, 0.08], [0.25, 0.1], [0.5, 0.1], [0.25, 0.12], [0.4, 0.2]],
        [[0.15, 0.30], [0.10, 0.45], [0.15, 0.35], [0.10, 0.50], [0.15, 0.45], [0.20, 0.35],
         [0.15, 0.55]],
    ),
}


def joint_motion(name):
    """Return times, positions, velocities and accelerations, one row per 2 ms."""
    sizes, frequencies = (np.array(values) for values in MOTIONS[name])
    time = np.arange(int(DURATION * RATE) + 1) / RATE

    # Fade in and out over 2 s, so that the motion starts and ends at rest.
    ramp = np.clip(np.minimum(time, DURATION - time) / 2.0, 0, 1)
    fade = ramp**3 * (10 - 15 * ramp + 6 * ramp**2)

    waves = np.sin(2 * np.pi * frequencies * time[:, None, None])
    position = HOME + fade[:, None] * (sizes * waves).sum(axis=2)
    velocity = np.gradient(position, time, axis=0)
    acceleration = np.gradient(velocity, time, axis=0)
    return time, position, velocity, acceleration


def main():
    parser = argparse.ArgumentParser(description="Write a joint motion to a CSV file.")
    parser.add_argument("name", choices=sorted(MOTIONS))
    parser.add_argument("file")
    arguments = parser.parse_args()

    time, *values = joint_motion(arguments.name)
    columns = ["time_s"] + [
        f"{kind}_{joint}"
        for kind in ("position", "velocity", "acceleration")
        for joint in range(1, 8)
    ]
    np.savetxt(
        arguments.file,
        np.column_stack([time, *values]),
        delimiter=",",
        header=",".join(columns),
        comments="",
        fmt="%.6f",
    )


if __name__ == "__main__":
    main()

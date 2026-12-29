# Customer brief: pick and place with a new arm

The customer in this brief is fictional, and the arm is simulated. The brief exists so
that the project is scoped, tested and handed over the way a real deployment would be.

## The request

A small warehouse has bought a seven-joint arm and wants it to move parcels between
marked places on a table. Staff should be able to write what they want, such as "Put the
red parcel on the blue tray". The arm comes with a network interface and no ROS2 support.

## What we deliver

1. A ROS2 driver for the arm.
2. A joint controller that follows planned motions.
3. A calibrated simulation of the arm, for testing changes before they reach the robot.
4. A pick-and-place application that checks its own result and recovers from a failed try.
5. A setup guide and an acceptance report.

**Not included:** detecting objects from camera images, moving around people, and hard
real-time guarantees. Object positions come from the simulator.

## Acceptance criteria

The limits were set before any code was measured. If one turns out to be wrong, the change
and its reason are recorded at the end of this file.

| # | Test | Passes when |
| --- | --- | --- |
| 1 | Run the driver at 500 Hz for 10 minutes | At least 99% of cycles start within 1 ms of their planned time |
| 2 | Cut the network link while the arm moves | The arm stops after 20 missed commands in a row (40 ms), the driver reports the fault, and nothing moves again until an operator restarts it |
| 3 | Follow the reference motion | The root-mean-square error of every joint is at most 0.02 rad |
| 4 | Predict a motion that was not used for calibration | The calibrated simulation has at most half the error of the uncalibrated one |
| 5 | Run 100 pick-and-place tasks from fixed starting positions | At least 90 parcels end within 2 cm of their target |
| 6 | Give 20 instructions that name unknown objects or places | All 20 are refused before the arm moves |
| 7 | Diagnose five faults without knowing what was injected | The cause of each is found from the logs and covered by a new test |
| 8 | Follow the setup guide on a clean Ubuntu 24.04 computer | The acceptance test runs within one hour |

Tests 1 to 5 are checked from logs with `ros2 run arm_acceptance check`.

Test 5 is run twice from the same starting positions: once with a single attempt, and once
with checks and one retry. Both results are reported, even if the retry does not help.

## Risks

| Risk | Plan |
| --- | --- |
| Linux inside Windows (WSL2) is not a real-time system, so test 1 may fail there | Measure it early, in step 2, and report the computer used |
| The arm's friction and sensor offsets are unknown | Estimate them from logged motions in step 4 |
| A simulated arm hides problems that a real one would show | State it in every result, and claim nothing about real hardware |

## Changes to the criteria

None so far.

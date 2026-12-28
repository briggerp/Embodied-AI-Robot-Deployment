# Acceptance report

All tests ran in simulation. Nothing here was measured on a physical robot.

| | |
| --- | --- |
| Date | |
| Software version | Git commit |
| Computer | Processor, operating system, WSL2 or not |
| Arm | Serial number |

| # | Criterion | Result | Passed | Log |
| --- | --- | --- | --- | --- |
| 1 | At least 99% of cycles within 1 ms over 10 minutes | | | |
| 2 | Safe stop after 20 missed commands | | | |
| 3 | Error of every joint at most 0.02 rad | | | |
| 4 | Calibration halves the prediction error | | | |
| 5 | At least 90 of 100 parcels within 2 cm | | | |
| 6 | All 20 unknown names refused before the arm moves | | | |
| 7 | Five faults diagnosed from logs | | | |
| 8 | Setup and acceptance test within one hour | | | |

## Single attempt compared with checks and one retry

Both results of test 5, over the same starting positions.

## Known limits

## Changes to the criteria

Copied from the customer brief.

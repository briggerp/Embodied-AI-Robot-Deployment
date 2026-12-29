# Environment notes: what the robot observes and which commands it accepts

These notes cover `FetchPickAndPlace-v4`, the simulated Fetch arm this project uses.
The numbers were measured with MuJoCo 4.2.0 and Gymnasium Robotics 1.4.3. Most of
them can be reproduced with:

```bash
python inspect_environment.py
```

## The points that matter most

1. **Keep closing the gripper while carrying.** A gripper command of 0 stops
   squeezing. In a test lift, the block rose 19.9 cm with -1 and stayed on the
   table with 0.
2. **The simulator has no names or colours for the task.** There is one block and
   one target position. Names such as "red object" or "blue platform" must be mapped
   to them by our own code.
3. **Some seeds start already solved.** In seeds 0 to 99, seeds 78 and 84 place the
   block within 5 cm of the target, so doing nothing counts as success. The benchmark
   should exclude such seeds or report them separately.
4. **An attempt lasts 50 steps by default**, which is 2 seconds of simulated time.

## The control loop

```python
obs, info = env.reset(seed=42)
obs, reward, terminated, truncated, info = env.step(action)
```

One step is 0.04 s of simulated time, so the robot takes 25 commands per second.
Positions are in metres in a fixed world frame: `x` points away from the robot, `y`
to the robot's left and `z` up. The table top is at `z` = 0.40.

## What the robot observes

`obs` is a dictionary with three arrays:

| Key | Size | Meaning |
| --- | --- | --- |
| `observation` | 25 | State of the gripper and block, listed below |
| `achieved_goal` | 3 | Where the block is now |
| `desired_goal` | 3 | Where the block should go |

The 25 values in `observation`:

| Index | Describes | Meaning | Unit |
| --- | --- | --- | --- |
| 0-2 | Robot | Gripper position (x, y, z) | m |
| 3-5 | Block | Block position, the same as `achieved_goal` | m |
| 6-8 | Both | Block position minus gripper position | m |
| 9-10 | Robot | Opening of the right and left finger, 0 to about 0.05 each | m |
| 11-13 | Block | Rotation about x, y and z (Euler angles) | rad |
| 14-16 | Both | Block velocity minus gripper velocity | m per step |
| 17-19 | Block | Angular velocity | rad per step |
| 20-22 | Robot | Gripper velocity | m per step |
| 23-24 | Robot | Velocity of the right and left finger | m per step |

**Velocities are per step, not per second.** The simulator multiplies them by 0.04,
so divide by 0.04 to get m/s or rad/s. The library's own table labels them m/s and
rad/s.

These are exact values read from the simulator. A physical robot would have to
estimate the block's position from cameras or other sensors, with errors.

### Examples from fixed seeds

| Seed | Gripper | Block | Target |
| --- | --- | --- | --- |
| 42 | 1.342, 0.749, 0.535 | 1.450, 0.808, 0.425 | 1.220, 0.892, 0.425 (on table) |
| 0 | 1.342, 0.749, 0.535 | 1.204, 0.604, 0.425 | 1.436, 0.873, 0.425 (on table) |
| 1 | 1.342, 0.749, 0.535 | 1.346, 0.884, 0.425 | 1.235, 0.884, 0.797 (in the air) |

- The same seed gives the same start every time. Resetting without a seed gives a new one.
- The gripper always starts in the same place, with its fingers closed.
- The block starts flat on the table, up to 15 cm from the gripper in x and in y, and
  at least 10 cm away overall. It is a 5 cm cube, so its centre rests at `z` = 0.425.
- The target is also within 15 cm in x and in y. About half the targets are on the
  table (50% of seeds 0 to 499). The rest are up to 45 cm above it.

## Which commands it accepts

An action is four numbers, each from -1 to 1:

| Index | Command | -1 | +1 |
| --- | --- | --- | --- |
| 0 | Move in x | Towards the robot | Away from the robot |
| 1 | Move in y | To the robot's right | To the robot's left |
| 2 | Move in z | Down | Up |
| 3 | Gripper | Close | Open |

We command the gripper, not the arm's joints. The simulator works out the joint
motion and tries to keep the gripper pointing straight down.

### Moving

- A move command is a step from the current position, not a destination. A command of
  1 asks for 5 cm, but the gripper covers only about 3.2 cm per step (2.9 cm on the
  first step from rest). A command of 0.5 covers about half that.
- To go to a point, send `(point - gripper position) / 0.05`, limited to -1 to 1, and
  repeat with each new observation.
- With all zeros, the gripper stops within about 3 mm. It then sinks slowly, by about
  7 mm over 49 steps.

- Every corner of the block and target area can be reached. Near the top far edge
  (`x` = 1.49, `z` = 0.87) the arm is almost fully stretched, so the gripper settled
  about 1 cm off and tilted by 16 to 18 degrees. Elsewhere it settled within 0.1 cm
  and 1 degree.

### Opening and closing

- Opening fully takes 2 steps and closing takes about 3.
- The gripper command is an offset in metres from the current finger opening, and each
  finger only travels 0.05. Any value of 0.05 or more therefore opens it almost as
  fast as 1. Use -1 and +1.
- With the block held, each finger reads about 0.024, not 0. This can help detect a
  failed grasp, because an empty closed gripper reads close to 0.

### Invalid commands

| Command | What happens |
| --- | --- |
| Values outside -1 to 1 | Limited to the range, with no warning |
| Wrong number of values | `ValueError: Action dimension mismatch` |
| `NaN` values | Accepted, but the simulation becomes unstable, with only a printed warning |
| Stepping before the first reset | `ResetNeeded` error |

Our code should therefore check for `NaN` before sending a command.

## How success and the end of an attempt are reported

- `info["is_success"]` is `1.0` when the block's centre is less than 5 cm from the
  target, otherwise `0.0`. It describes the current step only, so a block that passes
  through the target counts for that moment. `reset` returns an empty `info`.
- `reward` is `0` on success and `-1` otherwise.
- `terminated` is always `False`: the attempt does not stop on success, so our code
  must decide when to stop.
- `truncated` becomes `True` at step 50. The simulator still accepts steps after that,
  so our code must stop there. For longer attempts, pass `max_episode_steps` to
  `gymnasium.make`.

## Difference from the library documentation

The library says the gripper starts at `z` = 0.555. With the versions used here it
starts at 0.535, so the controller should read the position from `obs`.

## Sources

- [Fetch pick-and-place documentation](https://robotics.farama.org/envs/fetch/pick_and_place/)
- The installed Gymnasium Robotics 1.4.3 source: `envs/robot_env.py`,
  `envs/fetch/fetch_env.py` and `envs/fetch/pick_and_place.py`

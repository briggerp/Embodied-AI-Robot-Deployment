"""Print what the robot observes and how it responds to commands (no window).

The findings are explained in docs/environment_notes.md.
"""

import gymnasium
import gymnasium_robotics
import numpy as np

gymnasium.register_envs(gymnasium_robotics)
np.set_printoptions(precision=4, suppress=True)

# Name of each part of obs["observation"], and where it sits in the array.
OBSERVATION_PARTS = {
    "gripper position": slice(0, 3),
    "block position": slice(3, 6),
    "block minus gripper": slice(6, 9),
    "finger openings (right, left)": slice(9, 11),
    "block rotation": slice(11, 14),
    "block velocity minus gripper": slice(14, 17),
    "block angular velocity": slice(17, 20),
    "gripper velocity": slice(20, 23),
    "finger velocities (right, left)": slice(23, 25),
}


def command(x=0.0, y=0.0, z=0.0, gripper=0.0):
    return np.array([x, y, z, gripper], dtype=np.float32)


def show_observations(env, seeds):
    for seed in seeds:
        obs, _ = env.reset(seed=seed)
        print(f"\nSeed {seed}")
        for name, part in OBSERVATION_PARTS.items():
            print(f"  {name:32}{obs['observation'][part]}")
        print(f"  {'achieved_goal (block)':32}{obs['achieved_goal']}")
        print(f"  {'desired_goal (target)':32}{obs['desired_goal']}")


def show_movement(env):
    print("\nGripper movement over 5 steps, in cm")
    for name, action in {
        "x = +1": command(x=1),
        "x = +0.5": command(x=0.5),
        "x = +5 (clipped to 1)": command(x=5),
        "y = +1": command(y=1),
        "z = +1": command(z=1),
        "all zero": command(),
    }.items():
        obs, _ = env.reset(seed=42)
        start = obs["observation"][:3]
        for _ in range(5):
            obs, *_ = env.step(action)
        moved = (obs["observation"][:3] - start) * 100
        print(f"  {name:24}{moved.round(1)}")


def show_gripper(env):
    print("\nRight finger opening after each step, in cm")
    obs, _ = env.reset(seed=42)
    for value in (1, 0, -1):
        openings = []
        for _ in range(5):
            obs, *_ = env.step(command(gripper=value))
            openings.append(obs["observation"][9] * 100)
        print(f"  gripper = {value:+d}{'':12}{np.array(openings).round(1)}")


def lifted_height(env, gripper_while_lifting):
    """Grasp the block, lift for 20 steps, and return how far it rose in metres."""
    obs, _ = env.reset(seed=42)
    block = obs["achieved_goal"].copy()
    for target, gripper, steps in (
        (block + [0, 0, 0.1], 1, 15),  # move above the block, open
        (block, 1, 12),  # go down around it
        (block, -1, 6),  # close
        (block + [0, 0, 0.2], gripper_while_lifting, 20),  # lift
    ):
        for _ in range(steps):
            move = np.clip((target - obs["observation"][:3]) / 0.05, -1, 1)
            obs, *_ = env.step(command(*move, gripper))
    return obs["achieved_goal"][2] - block[2]


def show_grip_while_lifting(env):
    print("\nBlock height gained while lifting, in cm")
    for value in (-1, 0):
        print(f"  gripper = {value:+d}{'':12}{lifted_height(env, value) * 100:.1f}")


def count_solved_starts(env, seeds):
    solved = []
    for seed in seeds:
        obs, _ = env.reset(seed=seed)
        if np.linalg.norm(obs["achieved_goal"] - obs["desired_goal"]) < 0.05:
            solved.append(seed)
    print(f"\nSeeds {seeds[0]}-{seeds[-1]} that start with the task solved: {solved}")


if __name__ == "__main__":
    env = gymnasium.make("FetchPickAndPlace-v4", max_episode_steps=200)
    show_observations(env, seeds=(42, 0, 1))
    show_movement(env)
    show_gripper(env)
    show_grip_while_lifting(env)
    count_solved_starts(env, seeds=range(100))
    env.close()

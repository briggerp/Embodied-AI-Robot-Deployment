"""Check that the simulator and libraries work. Runs headless (no window)."""

import platform

import gymnasium
import gymnasium_robotics
import mujoco
import numpy as np
import torch

gymnasium.register_envs(gymnasium_robotics)

print("Python:", platform.python_version())
print("NumPy:", np.__version__)
print("PyTorch:", torch.__version__)
print("MuJoCo:", mujoco.__version__)
print("Gymnasium:", gymnasium.__version__)
print("Gymnasium Robotics:", gymnasium_robotics.__version__)
print("CUDA available:", torch.cuda.is_available())

env = gymnasium.make("FetchPickAndPlace-v4")
obs, info = env.reset(seed=42)
print("Environment started.")
print("Observation keys:", list(obs.keys()))
print("Action space:", env.action_space)

# One step confirms that the physics runs, not only that the model loads.
obs, reward, terminated, truncated, info = env.step(np.zeros(4, dtype=np.float32))
print("Physics step completed. Success flag:", bool(info["is_success"]))
env.close()

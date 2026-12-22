# Embodied AI Deployment: reliability-aware language-to-action

A small simulation project that will turn a natural-language instruction such as
"Pick up the red object and place it on the blue platform" into a structured robot
task, run it in a simulated pick-and-place environment, check the outcome, and
record the results.

**Question:** can a small reliability layer make a language-to-action pipeline more
robust and measurable when instructions or execution outcomes are imperfect?

**Scope:** this is a simulation-based deployment prototype. It is not a production
VLA, a newly trained foundation model, or a physical-robot deployment.

**Status:** environment setup and notes on the robot interface. The robot controller,
task parser, monitoring and benchmark are not written yet.

## Setup (Ubuntu 24.04, 64-bit)

You need about 6 GB of free disk space for the packages. PyTorch's standard Linux
build includes NVIDIA libraries, which take most of it. No GPU is needed.

Ubuntu 24.04 ships Python 3.12, and this project uses 3.11, so the steps use
[uv](https://docs.astral.sh/uv/) to install Python 3.11 beside the system version.

1. Install the basic tools and uv, then open a new terminal:

   ```bash
   sudo apt update && sudo apt install -y git curl
   curl -LsSf https://astral.sh/uv/install.sh | sh
   ```

2. Download the project, create the virtual environment and install the packages:

   ```bash
   git clone https://github.com/briggerp/Embodied-AI-Robot-Deployment.git
   cd Embodied-AI-Robot-Deployment
   uv python install 3.11
   uv venv --python 3.11 --seed .venv
   source .venv/bin/activate
   python -m pip install -r requirements-lock.txt
   ```

3. Check the setup:

   ```bash
   python check_setup.py
   ```

The check runs without a window. It passes if it reaches these lines:

```text
Environment started.
Observation keys: ['observation', 'achieved_goal', 'desired_goal']
Action space: Box(-1.0, 1.0, (4,), float32)
Physics step completed. Success flag: False
```

`Success flag: False` is expected, because the robot has not attempted the task.
`CUDA available: False` is also fine.

### On a Windows 10 computer

Use Ubuntu inside Windows through WSL2. It needs Windows 10 version 2004 (build
19041) or later. A simulator window, which later steps may use, needs build 19044
or later. See Microsoft's [install guide](https://learn.microsoft.com/en-us/windows/wsl/install)
and [notes on Linux windows](https://learn.microsoft.com/en-us/windows/wsl/tutorials/gui-apps).

In PowerShell as administrator, run `wsl --install`, restart, and open Ubuntu. Then
follow the setup steps above in the Ubuntu terminal. Keep the project in your Linux
home folder (`~`), not under `/mnt/c`, where file access is slower.

## Package versions

`requirements.txt` lists the packages the project uses directly.
`requirements-lock.txt` lists every installed package, for an exact repeat.

| Package | Version |
| --- | --- |
| Python | 3.11 |
| MuJoCo | 4.2.0 |
| Gymnasium | 1.4.0 |
| Gymnasium Robotics | 1.4.3 |
| PyTorch | 2.16.0 |
| torchvision | 0.29.2 |
| NumPy | 2.4.6 |
| pandas | 3.1.2 |
| Matplotlib | 3.11.2 |
| pytest | 9.2.0 |

The simulation environment is `FetchPickAndPlace-v4`.

## Robot interface

[docs/environment_notes.md](docs/environment_notes.md) explains what the robot
observes and which commands it accepts. To print the values behind it:

```bash
python inspect_environment.py
```

## Folders

- `src/`: robot control, task parsing, validation, execution and monitoring
- `experiments/`: the benchmark, with trial data in `experiments/results/`
- `tests/`: automated tests
- `docs/`: environment notes and failure analysis

`src/`, `experiments/` and `tests/` are empty until the code for each step is written.

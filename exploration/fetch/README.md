# Earlier exploration: the Fetch pick-and-place environment

The project began with `FetchPickAndPlace-v4` from Gymnasium Robotics. The
[environment notes](environment_notes.md) describe what that robot observes and which
commands it accepts.

The project moved on because this environment pulls the gripper to each commanded position
with a constraint instead of driving the joint motors. It therefore has no joint torques to
command, and nothing to calibrate.

## Run it

On Ubuntu 24.04, with [uv](https://docs.astral.sh/uv/) and about 6 GB of free disk space:

```bash
cd exploration/fetch
uv venv --python 3.11 --seed .venv
source .venv/bin/activate
python -m pip install -r requirements-lock.txt
python check_setup.py
python inspect_environment.py
```

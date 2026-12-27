# Embodied AI Robot Deployment

Bringing a robot arm into service, from the network interface to the customer handover, in
C++ and ROS2.

The project treats a simulated seven-joint arm as if it were a customer's new robot. The
software can only reach it over a network link that loses and delays packets, and its
friction and sensor offsets have to be found by experiment.

**Everything here runs in simulation.** No result in this repository was measured on a
physical robot.

## Status

| Step | Result | State |
| --- | --- | --- |
| 1. Scope and workspace | [Customer brief](docs/customer_brief.md), [arm interface](docs/arm_interface.md), tested packet library | Done |
| 2. Robot driver | C++ `ros2_control` driver that stops safely when the link drops | Next |
| 3. Joint controller | C++ torque controller with gravity compensation | Planned |
| 4. Simulation gap | Friction, delay and sensor offsets estimated from logs | Planned |
| 5. Task and recovery | Pick and place from a written instruction, with checks and one retry | Planned |
| 6. Fault diagnosis | Incident reports for faults injected without warning | Planned |
| 7. Handover | Acceptance report, setup guide and video | Planned |

## Build and test

With Docker, on any system that can run Linux containers:

```bash
git clone https://github.com/briggerp/embodied-ai-robot-deployment.git
cd embodied-ai-robot-deployment/ros2_ws
docker run --rm -it -v "$PWD":/ws -w /ws ros:jazzy-ros-base bash
colcon build
colcon test && colcon test-result --verbose
```

The last two commands run inside the container. To work without Docker on Ubuntu 24.04,
install [ROS2 Jazzy](https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html)
with `ros-jazzy-ros-base` and `ros-dev-tools`, run `source /opt/ros/jazzy/setup.bash`, and
use the same `colcon` commands. On Windows, use Ubuntu 24.04 through
[WSL2](https://learn.microsoft.com/en-us/windows/wsl/install).

## Folders

- `docs/`: the customer brief and the arm interface
- `ros2_ws/src/arm_protocol/`: encoding and checking of the network packets
- `exploration/fetch/`: earlier notes on a ready-made MuJoCo environment, and why the
  project moved on from it

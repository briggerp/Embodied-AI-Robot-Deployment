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
| 2. Robot driver | C++ `ros2_control` driver that stops safely when the link drops | In progress: the simulated arm runs, and the [driver](docs/driver_tasks.md) is next |
| 3. Joint controller | C++ torque controller with gravity compensation | Planned |
| 4. Simulation gap | Friction, delay and sensor offsets estimated from logs | Planned |
| 5. Task and recovery | Pick and place from a written instruction, with checks and one retry | Instruction parser done |
| 6. Fault diagnosis | Incident reports for faults injected without warning | Planned |
| 7. Handover | Acceptance report, setup guide and video | [Setup guide](docs/setup.md) done |

## Get started

The [setup guide](docs/setup.md) goes from Windows 10 or Ubuntu 24.04 to a running simulated
arm. In short, on Ubuntu 24.04:

```bash
git clone https://github.com/briggerp/embodied-ai-robot-deployment.git
cd embodied-ai-robot-deployment
./scripts/install_ubuntu.sh   # then open a new terminal in this folder
cd ros2_ws
colcon build --symlink-install
source install/setup.bash
ros2 run arm_sim arm_sim --view
```

## Folders

- `docs/`: the customer brief, the arm interface, the setup guide and report templates
- `scripts/`: installation on Ubuntu
- `ros2_ws/src/`:
  - `arm_protocol`: encodes and checks the network packets
  - `arm_sim`: the simulated arm, in MuJoCo, behind its network interface
  - `arm_description`: the arm's data sheet as a URDF
  - `arm_driver`: the ROS2 driver
  - `arm_tasks`: turns an instruction into a task, or refuses it
  - `arm_acceptance`: reference motions, and checks of logs against the customer's criteria
- `exploration/fetch/`: earlier notes on a ready-made MuJoCo environment, and why the
  project moved on from it

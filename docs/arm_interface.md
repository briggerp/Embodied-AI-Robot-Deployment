# Arm interface

This is the specification that the arm's supplier would give us. The simulated arm,
[`arm_sim`](../ros2_ws/src/arm_sim), implements it, and the ROS2 driver must follow it. The
packets are implemented in [`arm_protocol`](../ros2_ws/src/arm_protocol).

## Connection

- The arm and the computer exchange UDP packets. One UDP message holds one packet.
- The arm listens on port 5600 and sends its state to port 5601 of one configured
  computer. The addresses and ports are settings.
- The arm sends a state packet every 2 ms (500 Hz), whether or not it receives commands.
- The computer should answer every state packet with a command packet.

UDP does not guarantee delivery or order. Packets can be lost, late, repeated or swapped.

## Behaviour

| Mode | Brakes | Leaves this mode when |
| --- | --- | --- |
| Idle (0) | On | The first valid command arrives, which changes it to running |
| Running (1) | Off | A safety stop is triggered |
| Stopped (2) | On | The arm is restarted |

- **Torques are complete joint torques.** The arm does not compensate for gravity, so it
  falls if the first command is zero.
- **A missed command** makes the arm repeat the last torques for that cycle.
- **20 missed commands in a row** trigger a safety stop.
- **A torque above the limit** triggers a safety stop. The limits are 87 N m for joints 1
  to 4 and 12 N m for joints 5 to 7.
- **Invalid packets** are ignored and count as missed. So are commands whose sequence
  number is not newer than the last accepted one.

## Packets

All values are little-endian without padding. Real numbers are 64-bit IEEE 754. The
checksum is CRC-32, as used by Ethernet, over all the bytes before it. Sequence numbers
increase by one per packet and return to 0 after 4,294,967,295.

### Command, 80 bytes

| Offset | Size | Field | Unit |
| --- | --- | --- | --- |
| 0 | 4 | The characters `ARM1` | |
| 4 | 2 | Version, 1 | |
| 6 | 2 | Type, 1 | |
| 8 | 4 | Sequence number | |
| 12 | 56 | Torque of joints 1 to 7 | N m |
| 68 | 8 | Gripper width | m |
| 76 | 4 | Checksum | |

### State, 208 bytes

| Offset | Size | Field | Unit |
| --- | --- | --- | --- |
| 0 | 4 | The characters `ARM1` | |
| 4 | 2 | Version, 1 | |
| 6 | 2 | Type, 2 | |
| 8 | 4 | Sequence number | |
| 12 | 4 | Sequence number of the last accepted command | |
| 16 | 4 | Mode | |
| 20 | 8 | Time on the arm's own clock | µs |
| 28 | 56 | Position of joints 1 to 7 | rad |
| 84 | 56 | Velocity of joints 1 to 7 | rad/s |
| 140 | 56 | Torque of joints 1 to 7, from the motor current | N m |
| 196 | 8 | Gripper width | m |
| 204 | 4 | Checksum | |

Packets that contain NaN or infinity are invalid.

## Object positions

A separate system, standing in for a camera, sends the position of every parcel and tray to
port 5602 of the computer, 20 times a second. Each UDP message is one JSON object:

```json
{"time_s": 1.2, "objects": {"red parcel": [0.45, -0.1, 0.02, 0.0]}}
```

The four numbers are x, y and z of the centre in metres, and the rotation about the vertical
axis in radians. The origin is the middle of the arm's base, x points forwards, y to the left
and z up.

## Data sheet

[`arm_description`](../ros2_ws/src/arm_description) holds the masses, dimensions and limits
as a URDF. Two values cannot be fully expressed there:

- Each motor adds 0.1 kg m² of inertia to its joint.
- Viscous friction is 1 N m s/rad in every joint. The data sheet gives no other friction.

Every arm leaves the factory slightly different, so a real one will not match its data sheet
exactly. `--serial` selects one of these arms. Without it, the simulated arm matches the data
sheet.

## Where the rules come from

The missed-command and stop rules are modelled on the
[Franka Control Interface](https://frankarobotics.github.io/docs/_sources/requirements.rst.txt),
which runs at 1 kHz and stops after more than 20 lost packets in a row. This project uses
500 Hz because it has to run on an ordinary computer. The torque limits are those of the
[Franka Panda model](https://github.com/google-deepmind/mujoco_menagerie/tree/main/franka_emika_panda).

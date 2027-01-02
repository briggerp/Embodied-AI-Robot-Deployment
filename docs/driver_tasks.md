# Driver tasks

The driver is built in four tasks, each small enough to test by itself.

| Task | What it adds | How to know it works |
| --- | --- | --- |
| 1. Link monitor | Decides when the connection is lost | The tests that are already there pass |
| 2. UDP connection | Receives states and sends commands without blocking | The tests pass, and zero-torque commands release the brakes of `arm_sim`, so the arm falls |
| 3. `ros2_control` hardware | Makes the arm available to ROS2 controllers | `ros2 control list_hardware_interfaces` shows seven joints, and `/joint_states` follows the arm, also with `RMW_IMPLEMENTATION=rmw_cyclonedds_cpp` |
| 4. Timing and safe stop | Logs every cycle and reports faults | Criteria 1 and 2 of the [customer brief](customer_brief.md) pass |

## Task 1: link monitor

The arm sends a state every 2 ms over UDP, which can lose, delay, repeat and reorder
packets. The driver needs one place that decides which packets to use and when the
connection is gone. Because it needs neither a network nor a clock, it is easy to test.

**Your work:** write `ros2_ws/src/arm_driver/src/link_monitor.cpp`, and add the private
members to `include/arm_driver/link_monitor.hpp`. The comments in the header say what each
function has to do, and `test/test_link_monitor.cpp` checks it. The build includes your file
as soon as it exists:

```bash
cd ~/embodied-ai-robot-deployment/ros2_ws
colcon build --symlink-install --packages-up-to arm_driver
colcon test --packages-select arm_driver --event-handlers console_direct+
```

**Think about these before you start.** An interviewer could ask any of them:

- The sequence number returns to 0 after 4,294,967,295. How do you tell "newer" from "older"
  without a special case?
- Why does a repeated packet not show that the connection is alive?
- Why does `link_lost()` stay true when packets return?
- Why does the monitor count cycles instead of reading a clock? When would that be wrong?

When the tests pass, open a pull request for review.

## Task 2: UDP connection

The link monitor only sees numbers. This task gets real packets from the network, and sends
commands back. [`arm_protocol`](../ros2_ws/src/arm_protocol) already turns bytes into a
`State` and a `Command` into bytes. The [arm interface](arm_interface.md) describes the ports
and packets.

**Your work:** write `ros2_ws/src/arm_driver/src/udp_connection.cpp`, and add the private
members to `include/arm_driver/udp_connection.hpp`. The tests are in groups, so that you can
work step by step:

| Step | Functions | Tests |
| --- | --- | --- |
| 1. Open and close the socket | Constructor, destructor, `local_port` | `UdpConnectionOpen.*` |
| 2. Receive states | `receive`, `invalid_packets` | `UdpConnectionReceive.*` |
| 3. Send commands | `send` | `UdpConnectionSend.*` |
| 4. Move the arm | `main` in `src/release_brakes.cpp` | The arm falls |

Until a step is done, let its functions return a placeholder, so that the file compiles.
`test/fake_robot.hpp` uses the same Linux functions, so read it only when you are done.

```bash
cd ~/embodied-ai-robot-deployment/ros2_ws
colcon build --symlink-install --packages-up-to arm_driver
./build/arm_driver/test_udp_connection --gtest_filter='UdpConnectionOpen.*'
```

**Step 4** joins both tasks in a program. Every 2 ms it reads all the packets that have
arrived, passes their numbers to the link monitor, answers a new state with a command whose
torques are zero, and ends the cycle. It stops when the link is lost. Start the arm in one
window and the program in another:

```bash
source install/setup.bash
ros2 run arm_sim arm_sim --view
```

```bash
source install/setup.bash
ros2 run arm_driver release_brakes
```

**Think about these before you start:**

- Why must `receive()` never wait?
- What happens to a socket if the constructor throws after opening it?
- Why is copying a `UdpConnection` forbidden?
- Why read all the waiting packets in a cycle, and not only one?

## Task 3: `ros2_control` hardware

`ros2_control` separates controllers from hardware. A controller only reads and writes named
values, such as `joint1/position` and `joint1/effort`. A hardware plugin connects these names
to a real device. This task writes that plugin, so that any effort controller can use the arm.

The **controller manager** runs the loop now, 500 times a second:

1. `read()` of your plugin takes the newest state from the arm.
2. The controllers calculate.
3. `write()` of your plugin sends the torques.

It also decides which state the plugin is in:

| Call | From and to | What your plugin does |
| --- | --- | --- |
| `on_init` | Loaded | Reads its settings from the URDF |
| `on_configure` | Unconfigured to inactive | Opens the connection |
| `on_activate` | Inactive to active | Forgets old torques |
| `on_cleanup` | Inactive to unconfigured | Closes the connection |

**Already there:** the class in `include/arm_driver/arm_hardware.hpp`, the description that
lets ROS2 find the plugin (`arm_hardware.xml`), the URDF with the seven joints
(`urdf/arm.urdf.xacro`), the controllers (`config/controllers.yaml`) and a launch file.

**Your work:** write `ros2_ws/src/arm_driver/src/arm_hardware.cpp`.

| Step | Functions | Tests |
| --- | --- | --- |
| 1. Settings and connection | `on_init`, `on_configure`, `on_cleanup` | `ArmHardwareConnect.*` |
| 2. From the arm to ROS2 | `read` | `ArmHardwareRead.*` |
| 3. From ROS2 to the arm | `on_activate`, `write` | `ArmHardwareWrite.*` |
| 4. The whole chain | None | The arm moves in `/joint_states` |

```bash
cd ~/embodied-ai-robot-deployment/ros2_ws
colcon build --symlink-install --packages-up-to arm_driver
./build/arm_driver/test_arm_hardware --gtest_filter='ArmHardwareConnect.*'
```

**Step 4** needs three windows, each with `source install/setup.bash`. Start the arm, then
the driver:

```bash
ros2 run arm_sim arm_sim --view
```

```bash
ros2 launch arm_driver arm.launch.py
```

In the third window, look at the joints. Then send zero torques, which releases the brakes:

```bash
ros2 control list_hardware_interfaces
ros2 topic echo --once /joint_states
ros2 topic pub --once /torque_controller/commands std_msgs/msg/Float64MultiArray \
  "{data: [0, 0, 0, 0, 0, 0, 0]}"
ros2 topic echo --once /joint_states
```

Repeat it with `export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp` in every window before the other
commands, which makes ROS2 use another DDS implementation.

**Think about these before you start:**

- What does a controller gain from not knowing that the arm uses UDP?
- Why must an exception not leave `on_configure()`?
- Why does `write()` send nothing while a torque is NaN?
- What happens to the controllers when `read()` returns an error?

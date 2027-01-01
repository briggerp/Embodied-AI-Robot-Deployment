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

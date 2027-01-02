// Releases the brakes of the arm with zero torques, so that it falls. Ends when the
// connection is lost.
#include <chrono>
#include <iostream>
#include <thread>

#include "arm_driver/link_monitor.hpp"
#include "arm_driver/udp_connection.hpp"

int main() {
  arm_driver::UdpConnection connection("127.0.0.1", 5600, 5601);
  arm_driver::LinkMonitor monitor;
  arm_protocol::Command command;  // All torques start at zero.

  auto next_cycle = std::chrono::steady_clock::now();
  while (!monitor.link_lost()) {
    // Read everything that has arrived.
    bool new_state = false;
    while (const auto state = connection.receive()) {
      // A: give state->sequence to the monitor. If it accepts it, set new_state to true
      if (monitor.on_packet(state->sequence)) {
        new_state = true;
      }
    }

    if (new_state) {
      // B: add one to command.sequence, then send the command
      ++command.sequence;
      connection.send(command);
    }

    // C: tell the monitor that the cycle has ended
    monitor.end_cycle();

    // Wait for the next 2 ms cycle.
    next_cycle += std::chrono::milliseconds(2);
    std::this_thread::sleep_until(next_cycle);
  }

  std::cout << "Link lost. Accepted " << monitor.counts().accepted << " states, skipped "
            << monitor.counts().skipped << ".\n";
}

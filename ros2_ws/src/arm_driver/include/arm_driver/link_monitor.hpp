// Watches the state packets from the arm and decides when the connection is lost.
#pragma once

#include <cstdint>

namespace arm_driver {

class LinkMonitor {
 public:
  struct Counts {
    std::uint64_t accepted = 0;   // Packets newer than every packet before them.
    std::uint64_t skipped = 0;    // Sequence numbers missing between accepted packets.
    std::uint64_t discarded = 0;  // Packets that came late or were repeated.
  };

  // The connection counts as lost after this many cycles in a row without a new packet.
  explicit LinkMonitor(int max_missed_cycles = 20);

  // Call for every state packet. Returns true if the packet is newer than all before it,
  // and false if the driver should ignore it. The first packet is always accepted.
  bool on_packet(std::uint32_t sequence);

  // Call once at the end of every 2 ms cycle, after on_packet.
  void end_cycle();

  // Stays true once the connection is lost, even if packets return, until reset().
  // Before the first packet the monitor is waiting, and the connection is not lost.
  bool link_lost() const;

  const Counts& counts() const;

  // Back to the state after construction.
  void reset();

 private:
  int max_missed_cycles_;
  Counts counts_;
  bool has_packet_ = false;
  std::uint32_t last_sequence_ = 0;
  bool packet_this_cycle_ = false;
  int missed_cycles_ = 0;
  bool link_lost_ = false;
};

}  // namespace arm_driver

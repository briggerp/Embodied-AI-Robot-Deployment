#include "arm_driver/link_monitor.hpp"

namespace arm_driver {

LinkMonitor::LinkMonitor(int max_missed_cycles) : max_missed_cycles_(max_missed_cycles) {}

bool LinkMonitor::on_packet(std::uint32_t sequence) { 
    const std::uint32_t distance = sequence - last_sequence_;
    // A distance of half the counter range or more means the packet is older.
    constexpr std::uint32_t kHalfRange = 0x80000000U;
    if (has_packet_ && (distance == 0 || distance >= kHalfRange)) {
        ++counts_.discarded;
        return false;
    }
    if (has_packet_) {
        counts_.skipped += distance - 1;
    }
    has_packet_= true;
    last_sequence_ = sequence;
    ++counts_.accepted;
    return true; 
}

void LinkMonitor::end_cycle() {}

bool LinkMonitor::link_lost() const { return false; }

const LinkMonitor::Counts& LinkMonitor::counts() const { return counts_; }

void LinkMonitor::reset() {}

}  // namespace arm_driver

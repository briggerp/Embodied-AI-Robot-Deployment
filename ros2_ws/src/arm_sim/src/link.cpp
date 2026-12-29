#include "arm_sim/link.hpp"

#include <algorithm>
#include <utility>

namespace arm_sim {

void Link::push(double now, Packet packet) {
  std::uniform_real_distribution<double> share(0.0, 1.0);
  if (share(random_) < quality_.loss) return;
  const double arrival = now + quality_.delay_s + quality_.jitter_s * share(random_);
  const auto later =
      std::upper_bound(travelling_.begin(), travelling_.end(), arrival,
                       [](double time, const Travelling& other) { return time < other.arrival; });
  travelling_.insert(later, {arrival, std::move(packet)});
}

std::vector<Packet> Link::pop(double now) {
  std::vector<Packet> arrived;
  while (!travelling_.empty() && travelling_.front().arrival <= now) {
    arrived.push_back(std::move(travelling_.front().packet));
    travelling_.pop_front();
  }
  return arrived;
}

}  // namespace arm_sim

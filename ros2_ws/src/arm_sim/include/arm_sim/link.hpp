// One direction of an imperfect network link.
#pragma once

#include <cstdint>
#include <deque>
#include <random>
#include <vector>

namespace arm_sim {

using Packet = std::vector<std::uint8_t>;

struct LinkQuality {
  double loss = 0.0;  // Share of packets lost, 0 to 1.
  double delay_s = 0.0;
  double jitter_s = 0.0;  // Extra delay, spread evenly from 0 to this value.
};

class Link {
 public:
  Link(const LinkQuality& quality, std::uint32_t seed) : quality_(quality), random_(seed) {}

  void push(double now, Packet packet);

  // The packets that have arrived by now. Jitter can change their order.
  std::vector<Packet> pop(double now);

 private:
  struct Travelling {
    double arrival;
    Packet packet;
  };

  LinkQuality quality_;
  std::mt19937 random_;
  std::deque<Travelling> travelling_;
};

}  // namespace arm_sim

#pragma once

#include <cstdint>
#include <optional>
#include <string>

#include "arm_protocol/packets.hpp"

namespace arm_driver {

// The network connection to one arm. It never waits, because a control loop that has 2 ms
// per cycle cannot stop until the next packet arrives.
//
// It does not judge the order of the packets. That is the work of LinkMonitor.
class UdpConnection {
 public:
  // Opens a UDP socket that listens on `local_port` and belongs to the arm at
  // `robot_address` (IPv4, such as "127.0.0.1") and `robot_port`. With a `local_port` of 0,
  // Linux picks a free port. Throws an exception derived from std::exception if the address
  // is not valid or the port is in use. The arm does not have to be running yet.
  UdpConnection(const std::string& robot_address, std::uint16_t robot_port,
                std::uint16_t local_port);

  // Closes the socket.
  ~UdpConnection();

  // Two objects must never own the same socket, so copying is not allowed.
  UdpConnection(const UdpConnection&) = delete;
  UdpConnection& operator=(const UdpConnection&) = delete;

  // The port that the socket listens on.
  std::uint16_t local_port() const;

  // The next valid state that has arrived, oldest first, or std::nullopt if there is none.
  // Invalid packets are counted and skipped. Packets from other senders are ignored.
  std::optional<arm_protocol::State> receive();

  // Sends one command to the arm. Returns false if Linux did not accept it. True does not
  // mean that it arrived, because UDP gives no answer.
  bool send(const arm_protocol::Command& command);

  // Packets from the arm that could not be decoded.
  std::uint64_t invalid_packets() const;
  
 private:
  int socket_ = -1;
  std::uint64_t invalid_packets_ = 0;
};

}  // namespace arm_driver

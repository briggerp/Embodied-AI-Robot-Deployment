#include "arm_driver/udp_connection.hpp"

#include <arpa/inet.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <unistd.h>

#include <stdexcept>

namespace arm_driver {

UdpConnection::UdpConnection(const std::string& robot_address, std::uint16_t robot_port,
                             std::uint16_t local_port) {
  // 1. Write down the robot's address.
  sockaddr_in robot{};
  robot.sin_family = AF_INET;
  robot.sin_port = htons(robot_port);
  if (inet_pton(AF_INET, robot_address.c_str(), &robot.sin_addr) != 1) {
    throw std::invalid_argument("Not an IPv4 address: " + robot_address);
  }

  // 2. Write down our own address.
  sockaddr_in own{};
  own.sin_family = AF_INET;
  own.sin_port = htons(local_port);
  own.sin_addr.s_addr = htonl(INADDR_ANY);

  // 3. Ask Linux for a UDP socket that never waits.
  socket_ = socket(AF_INET, SOCK_DGRAM | SOCK_NONBLOCK, 0);
  if (socket_ < 0) throw std::runtime_error("Cannot open a UDP socket");

  // 4. Listen on our own port.
  if (bind(socket_, reinterpret_cast<const sockaddr*>(&own), sizeof(own)) != 0) {
    // A: clean up before the next line
    close(socket_);
    throw std::runtime_error("Cannot listen on port " + std::to_string(local_port));
  }

  // B: connect the socket to the robot, in the same way as step 4
  if (connect(socket_, reinterpret_cast<const sockaddr*>(&robot), sizeof(robot)) != 0) {
    close(socket_);
    throw std::runtime_error("Cannot connect on port " + std::to_string(local_port));
  }
}

UdpConnection::~UdpConnection() {
  // C: close the socket
  close(socket_);
}

std::uint16_t UdpConnection::local_port() const {
  sockaddr_in own{};
  socklen_t size = sizeof(own);
  getsockname(socket_, reinterpret_cast<sockaddr*>(&own), &size);
  return ntohs(own.sin_port);
}

std::optional<arm_protocol::State> UdpConnection::receive() { return std::nullopt; }  // Step 2

bool UdpConnection::send(const arm_protocol::Command& /*command*/) { return false; }  // Step 3

std::uint64_t UdpConnection::invalid_packets() const { return invalid_packets_; }

}  // namespace arm_driver

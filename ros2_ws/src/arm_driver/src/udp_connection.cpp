#include "arm_driver/udp_connection.hpp"

#include <arpa/inet.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <unistd.h>

#include <array>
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

std::optional<arm_protocol::State> UdpConnection::receive() {  // Step 2
  std::array<std::uint8_t, 2048> buffer{};
  while (true) {
    const ssize_t size = recv(socket_, buffer.data(), buffer.size(), 0);
    if (size < 0) {
      return std::nullopt;
    }

    arm_protocol::State state;
    const auto result =
        arm_protocol::decode(buffer.data(), static_cast<std::size_t>(size), state);

    if (result == arm_protocol::DecodeResult::kOk) { 
        return state;
     }

    else {
        ++invalid_packets_;
    }
  }
}

bool UdpConnection::send(const arm_protocol::Command& command) {  // Step 3
  // Turn the command into bytes.
  const auto bytes = arm_protocol::encode(command);

  // Hand the bytes to Linux. It returns how many bytes it accepted, or -1.
  const ssize_t sent = ::send(socket_, bytes.data(), bytes.size(), 0);

  // True if Linux accepted all the bytes.
  return sent == static_cast<ssize_t>(bytes.size());
}

std::uint64_t UdpConnection::invalid_packets() const { return invalid_packets_; }

}  // namespace arm_driver

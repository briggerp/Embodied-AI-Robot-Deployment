// A minimal arm for the tests. It uses the same Linux functions as UdpConnection, so read it
// only after you have written your own version.
#pragma once

#include <arpa/inet.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <unistd.h>

#include <cstddef>
#include <cstdint>
#include <stdexcept>
#include <vector>

class FakeRobot {
 public:
  FakeRobot() {
    sockaddr_in own = address(0);
    socklen_t size = sizeof(own);
    timeval limit{};
    limit.tv_sec = 1;
    if (descriptor_ < 0 || bind(descriptor_, reinterpret_cast<sockaddr*>(&own), size) != 0 ||
        getsockname(descriptor_, reinterpret_cast<sockaddr*>(&own), &size) != 0 ||
        setsockopt(descriptor_, SOL_SOCKET, SO_RCVTIMEO, &limit, sizeof(limit)) != 0) {
      throw std::runtime_error("Cannot start the fake robot");
    }
    port_ = ntohs(own.sin_port);
  }
  ~FakeRobot() { close(descriptor_); }
  FakeRobot(const FakeRobot&) = delete;
  FakeRobot& operator=(const FakeRobot&) = delete;

  std::uint16_t port() const { return port_; }

  void send(const std::uint8_t* data, std::size_t size, std::uint16_t to_port) const {
    const sockaddr_in to = address(to_port);
    if (sendto(descriptor_, data, size, 0, reinterpret_cast<const sockaddr*>(&to), sizeof(to)) <
        0) {
      throw std::runtime_error("The fake robot cannot send");
    }
  }

  // Waits up to a second. The result is empty if nothing arrived.
  std::vector<std::uint8_t> receive() const {
    std::vector<std::uint8_t> buffer(2048);
    const ssize_t size = recv(descriptor_, buffer.data(), buffer.size(), 0);
    buffer.resize(size > 0 ? static_cast<std::size_t>(size) : 0);
    return buffer;
  }

 private:
  static sockaddr_in address(std::uint16_t port) {
    sockaddr_in result{};
    result.sin_family = AF_INET;
    result.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    result.sin_port = htons(port);
    return result;
  }

  int descriptor_ = socket(AF_INET, SOCK_DGRAM, 0);
  std::uint16_t port_ = 0;
};

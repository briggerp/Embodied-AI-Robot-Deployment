// Runs the simulated arm in real time behind the network interface in docs/arm_interface.md.
#include <arpa/inet.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <unistd.h>

#include <ament_index_cpp/get_package_share_directory.hpp>
#include <atomic>
#include <chrono>
#include <csignal>
#include <cstdio>
#include <exception>
#include <mutex>
#include <optional>
#include <stdexcept>
#include <string>
#include <thread>

#include "arm_sim/arm.hpp"
#ifdef ARM_SIM_VIEWER
#include "arm_sim/viewer.hpp"
#endif

namespace {

using namespace arm_sim;  // NOLINT

constexpr char kUsage[] =
    R"(Usage: arm_sim [options]

The arm
  --serial N          The arm with this serial number. Without it, the arm matches its
                      data sheet exactly.
  --fault N           Start fault case 1 to 5 of this arm. Needs --serial.
  --shuffle N         Place the parcels at random. The same N gives the same places.
  --reveal            Print the hidden properties of the arm, and its fault, then exit.

The network
  --computer IP       Where to send the state (127.0.0.1)
  --port N            Port on which the arm listens for commands (5600)
  --state-port N      Port on the computer for the state (5601)
  --scene-port N      Port on the computer for object positions (5602)
  --loss X            Share of packets lost in each direction, 0 to 1 (0)
  --delay-ms X        Delay in each direction (0)
  --jitter-ms X       Extra random delay of up to this much (0)

Running
  --view              Show the arm in a window
  --duration S        Stop after this many seconds
)";

struct Options {
  std::optional<std::uint64_t> serial;
  int fault = 0;
  std::optional<std::uint32_t> shuffle;
  bool reveal = false;
  std::string computer = "127.0.0.1";
  std::uint16_t port = 5600;
  std::uint16_t state_port = 5601;
  std::uint16_t scene_port = 5602;
  LinkQuality link;
  bool view = false;
  double duration = 0.0;
};

double number(const std::string& name, const std::string& text, double low, double high) {
  std::size_t used = 0;
  double value = 0.0;
  try {
    value = std::stod(text, &used);
  } catch (const std::exception&) {
    used = 0;
  }
  if (used == 0 || used != text.size() || !(value >= low && value <= high)) {
    throw std::invalid_argument("Invalid value for " + name + ": " + text);
  }
  return value;
}

Options parse(int argc, char** argv) {
  Options options;
  for (int i = 1; i < argc; ++i) {
    const std::string name = argv[i];
    if (name == "--reveal") {
      options.reveal = true;
      continue;
    }
    if (name == "--view") {
      options.view = true;
      continue;
    }
    if (i + 1 == argc) throw std::invalid_argument("Unknown option or missing value: " + name);
    const std::string text = argv[++i];
    const auto value = [&](double low, double high) { return number(name, text, low, high); };
    if (name == "--serial") {
      options.serial = static_cast<std::uint64_t>(value(1, 1e9));
    } else if (name == "--fault") {
      options.fault = static_cast<int>(value(1, kFaultCases));
    } else if (name == "--shuffle") {
      options.shuffle = static_cast<std::uint32_t>(value(0, 1e9));
    } else if (name == "--computer") {
      options.computer = text;
    } else if (name == "--port") {
      options.port = static_cast<std::uint16_t>(value(1, 65535));
    } else if (name == "--state-port") {
      options.state_port = static_cast<std::uint16_t>(value(1, 65535));
    } else if (name == "--scene-port") {
      options.scene_port = static_cast<std::uint16_t>(value(1, 65535));
    } else if (name == "--loss") {
      options.link.loss = value(0, 1);
    } else if (name == "--delay-ms") {
      options.link.delay_s = value(0, 1000) / 1000;
    } else if (name == "--jitter-ms") {
      options.link.jitter_s = value(0, 1000) / 1000;
    } else if (name == "--duration") {
      options.duration = value(0, 1e6);
    } else {
      throw std::invalid_argument("Unknown option: " + name);
    }
  }
  if (options.fault != 0 && !options.serial) {
    throw std::invalid_argument("--fault needs --serial");
  }
  return options;
}

class Socket {
 public:
  Socket(const std::string& computer, std::uint16_t port) {
    descriptor_ = socket(AF_INET, SOCK_DGRAM | SOCK_NONBLOCK, 0);
    if (descriptor_ < 0) throw std::runtime_error("Cannot create a UDP socket");
    if (inet_pton(AF_INET, computer.c_str(), &computer_) != 1) {
      close(descriptor_);
      throw std::invalid_argument("Not an IPv4 address: " + computer);
    }
    sockaddr_in own{};
    own.sin_family = AF_INET;
    own.sin_addr.s_addr = htonl(INADDR_ANY);
    own.sin_port = htons(port);
    if (bind(descriptor_, reinterpret_cast<const sockaddr*>(&own), sizeof(own)) != 0) {
      close(descriptor_);
      throw std::runtime_error("Port " + std::to_string(port) + " is in use");
    }
  }
  ~Socket() { close(descriptor_); }
  Socket(const Socket&) = delete;
  Socket& operator=(const Socket&) = delete;

  std::vector<Packet> receive_all() {
    std::vector<Packet> packets;
    std::uint8_t buffer[2048];
    ssize_t size = 0;
    while ((size = recv(descriptor_, buffer, sizeof(buffer), 0)) >= 0) {
      packets.emplace_back(buffer, buffer + size);
    }
    return packets;
  }

  // Nobody may be listening yet, so a failed send is not an error.
  void send(const void* data, std::size_t size, std::uint16_t port) {
    sockaddr_in to{};
    to.sin_family = AF_INET;
    to.sin_addr = computer_;
    to.sin_port = htons(port);
    sendto(descriptor_, data, size, 0, reinterpret_cast<const sockaddr*>(&to), sizeof(to));
  }

 private:
  int descriptor_ = -1;
  in_addr computer_{};
};

std::string scene_message(const Arm& arm) {
  std::string text = "{\"time_s\": " + std::to_string(arm.time()) + ", \"objects\": {";
  const char* separator = "";
  for (const SceneObject& object : arm.scene()) {
    char entry[200];
    std::snprintf(entry, sizeof(entry), "%s\"%s\": [%.4f, %.4f, %.4f, %.4f]", separator,
                  object.name.c_str(), object.x, object.y, object.z, object.yaw);
    text += entry;
    separator = ", ";
  }
  return text + "}}";
}

const char* name_of(arm_protocol::RobotMode mode) {
  switch (mode) {
    case arm_protocol::RobotMode::kIdle:
      return "idle, brakes on";
    case arm_protocol::RobotMode::kRunning:
      return "running, brakes off";
    case arm_protocol::RobotMode::kStopped:
      return "stopped, brakes on";
  }
  return "unknown";
}

std::atomic<bool> running{true};

void run_arm(Arm& arm, std::mutex& mutex, const Options& options) {
  using Clock = std::chrono::steady_clock;
  constexpr auto kPeriod = std::chrono::microseconds(2000);
  constexpr int kSceneEvery = 25;  // cycles, which gives 20 Hz

  Socket socket(options.computer, options.port);
  Link commands(options.link, 1);
  Link states(options.link, 2);
  auto mode = arm.state().mode;
  auto next = Clock::now();

  for (std::uint64_t cycle = 0; running; ++cycle) {
    const double now = arm.time();
    for (Packet& packet : socket.receive_all()) commands.push(now, std::move(packet));
    std::vector<Packet> new_states;
    std::string scene;
    {
      const std::lock_guard<std::mutex> lock(mutex);
      arm.cycle(commands.pop(now));
      new_states = arm.state_packets();
      if (cycle % kSceneEvery == 0) scene = scene_message(arm);
    }
    for (Packet& packet : new_states) states.push(now, std::move(packet));
    for (const Packet& packet : states.pop(now)) {
      socket.send(packet.data(), packet.size(), options.state_port);
    }
    if (!scene.empty()) socket.send(scene.data(), scene.size(), options.scene_port);

    if (arm.state().mode != mode) {
      mode = arm.state().mode;
      std::printf("%8.3f s  %s%s%s\n", arm.time(), name_of(mode),
                  arm.stop_reason().empty() ? "" : ": ", arm.stop_reason().c_str());
      std::fflush(stdout);
    }
    if (options.duration > 0 && arm.time() >= options.duration) running = false;

    next += kPeriod;
    // After a long pause, such as a sleeping laptop, carry on instead of catching up.
    if (Clock::now() - next > std::chrono::milliseconds(100)) next = Clock::now();
    std::this_thread::sleep_until(next);
  }
  std::printf("%8.3f s  finished, %llu commands missed\n", arm.time(),
              static_cast<unsigned long long>(arm.total_missed()));
}

int run(const Options& options) {
  const Unit unit = options.serial ? unit_from_serial(*options.serial) : data_sheet_unit();
  const auto fault = fault_from_case(options.serial.value_or(0), options.fault);
  if (options.reveal) {
    std::fputs(describe(unit).c_str(), stdout);
    if (fault) std::fputs(describe(*fault).c_str(), stdout);
    return 0;
  }

  const std::string share = ament_index_cpp::get_package_share_directory("arm_sim");
  Arm arm(share + "/model/scene.xml", unit, fault);
  if (options.shuffle) arm.shuffle_parcels(*options.shuffle);

  std::signal(SIGINT, [](int) { running = false; });
  std::signal(SIGTERM, [](int) { running = false; });
  std::printf("The arm listens on port %d and sends its state to %s:%d.\n", options.port,
              options.computer.c_str(), options.state_port);
  std::fflush(stdout);

  std::mutex mutex;
  if (!options.view) {
    run_arm(arm, mutex, options);
    return 0;
  }
#ifdef ARM_SIM_VIEWER
  std::exception_ptr error;
  std::thread loop([&] {
    try {
      run_arm(arm, mutex, options);
    } catch (...) {
      error = std::current_exception();
      running = false;
    }
  });
  try {
    show(arm, mutex, running);
  } catch (...) {
    error = std::current_exception();
  }
  running = false;
  loop.join();
  if (error) std::rethrow_exception(error);
  return 0;
#else
  throw std::runtime_error("Built without a window. Install libglfw3-dev and build again.");
#endif
}

}  // namespace

int main(int argc, char** argv) {
  if (argc == 2 && (std::string(argv[1]) == "--help" || std::string(argv[1]) == "-h")) {
    std::fputs(kUsage, stdout);
    return 0;
  }
  try {
    return run(parse(argc, argv));
  } catch (const std::invalid_argument& error) {
    std::fprintf(stderr, "%s\n\n%s", error.what(), kUsage);
    return 2;
  } catch (const std::exception& error) {
    std::fprintf(stderr, "%s\n", error.what());
    return 1;
  }
}

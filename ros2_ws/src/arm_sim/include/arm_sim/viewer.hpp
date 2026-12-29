// A window that shows the simulated arm. Drag to turn the view, scroll to zoom.
#pragma once

#include <atomic>
#include <mutex>

#include "arm_sim/arm.hpp"

namespace arm_sim {

// Draws until the window is closed or `running` becomes false. Must run on the main thread.
// `mutex` protects `arm`.
void show(const Arm& arm, std::mutex& mutex, const std::atomic<bool>& running);

}  // namespace arm_sim

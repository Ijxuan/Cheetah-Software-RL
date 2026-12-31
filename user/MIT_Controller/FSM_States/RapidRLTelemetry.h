#pragma once

#include <array>
#include <atomic>
#include <cstdint>
#include <pthread.h>
#include <lcm/lcm-cpp.hpp>
#include "rl_onnx_trace_lcmt.hpp"
#include "rl_robot_state_lcmt.hpp"
#include "rl_nav_trace_lcmt.hpp"

namespace rapid_rl {

// Single control-thread producer, single telemetry-thread consumer. No retry,
// no overwriting a frame while the consumer is copying it.
template <typename Frame, unsigned Slots = 64>
class TelemetryQueue {
  static_assert(Slots > 1 && std::atomic<unsigned>::is_always_lock_free);
 public:
  bool push(const Frame& frame) noexcept {
    const unsigned i = write_.load(std::memory_order_relaxed);
    const unsigned next = (i + 1) % Slots;
    if (next == read_.load(std::memory_order_acquire)) return false;
    frames_[i] = frame;
    write_.store(next, std::memory_order_release);
    return true;
  }

  bool pop(Frame& frame) noexcept {
    const unsigned i = read_.load(std::memory_order_relaxed);
    if (i == write_.load(std::memory_order_acquire)) return false;
    frame = frames_[i];
    read_.store((i + 1) % Slots, std::memory_order_release);
    return true;
  }

 private:
  std::array<Frame, Slots> frames_{};
  std::atomic<unsigned> write_{0};
  std::atomic<unsigned> read_{0};
};

class TelemetryPublisher {
 public:
  explicit TelemetryPublisher(lcm::LCM& bus) : bus_(bus) {}
  ~TelemetryPublisher();
  bool start() noexcept;
  void submit(const rl_robot_state_lcmt& state) noexcept {
    if (started_) states_.push(state);
  }
  void submit(rl_nav_trace_lcmt& nav) noexcept {
    nav.queue_drops = nav_drops_;
    if (!started_ || !nav_.push(nav)) ++nav_drops_;
  }
  void submit(rl_onnx_trace_lcmt& trace) noexcept {
    trace.queue_drops = drops_;
    if (!started_ || !traces_.push(trace)) ++drops_;
  }

 private:
  void publishLoop();
  lcm::LCM& bus_;
  TelemetryQueue<rl_robot_state_lcmt> states_;
  TelemetryQueue<rl_onnx_trace_lcmt> traces_;
  TelemetryQueue<rl_nav_trace_lcmt> nav_;
  int64_t nav_drops_ = 0;
  int64_t drops_ = 0;
  bool started_ = false;
  std::atomic<bool> stop_{false};
  pthread_t thread_{};
};

}  // namespace rapid_rl

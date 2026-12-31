#include "RapidRLTelemetry.h"

#include <chrono>
#include <thread>

namespace rapid_rl {

bool TelemetryPublisher::start() noexcept {
  if (started_ || !bus_.good()) return started_;
  // HardwareBridge can run under SCHED_FIFO. Never inherit its priority.
  pthread_attr_t attr;
  if (pthread_attr_init(&attr)) return false;
  sched_param normal{};
  started_ = !pthread_attr_setinheritsched(&attr, PTHREAD_EXPLICIT_SCHED) &&
             !pthread_attr_setschedpolicy(&attr, SCHED_OTHER) &&
             !pthread_attr_setschedparam(&attr, &normal) &&
             !pthread_attr_setstacksize(&attr, 512 * 1024) &&
             !pthread_create(&thread_, &attr, [](void* self) -> void* {
               static_cast<TelemetryPublisher*>(self)->publishLoop();
               return nullptr;
             }, this);
  pthread_attr_destroy(&attr);
  return started_;
}

TelemetryPublisher::~TelemetryPublisher() {
  if (started_) {
    stop_.store(true);
    pthread_join(thread_, nullptr);
  }
}

void TelemetryPublisher::publishLoop() {
  int64_t errors = 0, nav_errors = 0;
  rl_nav_trace_lcmt nav;
  rl_robot_state_lcmt state;
  rl_onnx_trace_lcmt trace;
  while (true) {
    const bool stopping = stop_.load();
    bool idle = true;
    if (states_.pop(state)) {
      idle = false;
      try {
        bus_.publish("rl_robot_state", &state);
      } catch (...) {
        // Dropped legacy states are visible as sequence gaps.
      }
    }
    if (traces_.pop(trace)) {
      idle = false;
      timespec mono{}, wall{};
      clock_gettime(CLOCK_MONOTONIC, &mono);
      clock_gettime(CLOCK_REALTIME, &wall);
      trace.publish_us = mono.tv_sec * 1000000LL + mono.tv_nsec / 1000;
      trace.publish_unix_us = wall.tv_sec * 1000000LL + wall.tv_nsec / 1000;
      trace.publish_errors = errors;
      try {
        if (bus_.publish("rl_onnx_trace", &trace) != 0) ++errors;
      } catch (...) {
        ++errors;
      }
    }
    if (nav_.pop(nav)) {
      idle = false;
      nav.publish_errors = nav_errors;
      try {
        if (bus_.publish("rl_nav_trace", &nav) != 0) ++nav_errors;
      } catch (...) {
        ++nav_errors;
      }
    }
    if (idle) {
      if (stopping) break;
      std::this_thread::sleep_for(std::chrono::milliseconds(2));
    }
  }
}

}  // namespace rapid_rl

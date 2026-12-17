#ifndef PROJECT_MOTOR_FEEDBACK_H
#define PROJECT_MOTOR_FEEDBACK_H

#include <array>
#include <atomic>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <string>

#include "RapidRLBuildConfig.h"
#include "motor_feedback_lcmt.hpp"

struct TiBoardCommand;

constexpr char kMotorFeedbackChannel[] = "motor_feedback";
constexpr int kMotorFeedbackLegs = 4;
constexpr int kMotorFeedbackJointsPerLeg = 3;
constexpr int kMotorFeedbackJointCount =
    kMotorFeedbackLegs * kMotorFeedbackJointsPerLeg;

// Only the message goes on the wire. Keep the two angles from the same reply.
struct MotorFeedbackSample {
  motor_feedback_lcmt message{};
#if ECAT_ENABLE_MOTOR_FEEDBACK_LOG
  std::array<float, kMotorFeedbackJointCount> motor_q{};
#endif
};

#if ECAT_ENABLE_MOTOR_FEEDBACK_LOG
class MotorFeedbackDisplay {
 public:
  using Clock = std::chrono::steady_clock;
  std::string formatIfDue(const MotorFeedbackSample& sample, Clock::time_point now);

 private:
  Clock::time_point _nextPrint{};
};
#endif

class MotorFeedback {
 public:
  MotorFeedback();

  void beginCycle(int64_t utime, bool receive_ok);
  void observe(int leg, int joint, const uint8_t* payload, uint16_t code,
               float scaled, float motor_q, float q, float qd);
  const MotorFeedbackSample& withCommands(const TiBoardCommand* commands);

 private:
  static constexpr std::size_t kReplyBytes = 6;
  std::array<std::array<uint8_t, kReplyBytes>, kMotorFeedbackLegs> _lastReply{};
  std::array<bool, kMotorFeedbackLegs> _seenReply{};
  MotorFeedbackSample _sample{};
  bool _receiveOk = false;
};

// A single EtherCAT producer and a single LCM consumer own opposite ends.
class MotorFeedbackQueue {
 public:
  bool push(const MotorFeedbackSample& sample);
  bool pop(MotorFeedbackSample& sample);

 private:
  static constexpr unsigned kCapacity = 256;
  static_assert(ATOMIC_INT_LOCK_FREE == 2, "Motor feedback queue requires lock-free indices");
  std::array<MotorFeedbackSample, kCapacity> _samples{};
  std::atomic<unsigned> _read{0};
  std::atomic<unsigned> _write{0};
};

#endif

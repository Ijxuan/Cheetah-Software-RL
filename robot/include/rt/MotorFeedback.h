#ifndef PROJECT_MOTOR_FEEDBACK_H
#define PROJECT_MOTOR_FEEDBACK_H

#include <array>
#include <atomic>
#include <cstddef>
#include <cstdint>

#include "motor_feedback_lcmt.hpp"

struct TiBoardCommand;

constexpr char kMotorFeedbackChannel[] = "motor_feedback";
constexpr int kMotorFeedbackLegs = 4;
constexpr int kMotorFeedbackJointsPerLeg = 3;
constexpr int kMotorFeedbackJointCount =
    kMotorFeedbackLegs * kMotorFeedbackJointsPerLeg;

class MotorFeedback {
 public:
  MotorFeedback();

  void beginCycle(int64_t utime, bool receive_ok);
  void observe(int leg, int joint, const uint8_t* payload, uint16_t code,
               float scaled, float q, float qd);
  const motor_feedback_lcmt& withCommands(const TiBoardCommand* commands);

 private:
  static constexpr std::size_t kReplyBytes = 6;
  std::array<std::array<uint8_t, kReplyBytes>, kMotorFeedbackLegs> _lastReply{};
  std::array<bool, kMotorFeedbackLegs> _seenReply{};
  motor_feedback_lcmt _message{};
  bool _receiveOk = false;
};

// A single EtherCAT producer and a single LCM consumer own opposite ends.
class MotorFeedbackQueue {
 public:
  bool push(const motor_feedback_lcmt& message);
  bool pop(motor_feedback_lcmt& message);

 private:
  static constexpr unsigned kCapacity = 256;
  static_assert(ATOMIC_INT_LOCK_FREE == 2, "Motor feedback queue requires lock-free indices");
  std::array<motor_feedback_lcmt, kCapacity> _messages{};
  std::atomic<unsigned> _read{0};
  std::atomic<unsigned> _write{0};
};

#endif

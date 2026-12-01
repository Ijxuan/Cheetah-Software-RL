#include "rt/MotorFeedback.h"

#include <algorithm>
#include <limits>

#include "SimUtilities/ti_boardcontrol.h"

MotorFeedback::MotorFeedback() {
  for (int index = 0; index < kMotorFeedbackJointCount; ++index) {
    _message.feedback_code[index] = -1;
    _message.feedback_scaled[index] = std::numeric_limits<float>::quiet_NaN();
    _message.q[index] = std::numeric_limits<float>::quiet_NaN();
    _message.qd[index] = std::numeric_limits<float>::quiet_NaN();
  }
}

void MotorFeedback::beginCycle(int64_t utime, bool receive_ok) {
  _receiveOk = receive_ok;
  ++_message.cycle_seq;
  _message.cycle_utime = utime;
  for (int index = 0; index < kMotorFeedbackJointCount; ++index) {
    _message.status[index] = _message.feedback_code[index] < 0
        ? motor_feedback_lcmt::NEVER_RECEIVED : motor_feedback_lcmt::CACHED;
  }
}

void MotorFeedback::observe(int leg, int joint, const uint8_t* payload,
                            uint16_t code, float scaled, float q, float qd) {
  if (!_receiveOk) {
    return;
  }

  const int index = leg * kMotorFeedbackJointsPerLeg + joint;
  auto& last_reply = _lastReply[leg];
  if (_seenReply[leg] && std::equal(last_reply.begin(), last_reply.end(), payload)) {
    _message.status[index] = motor_feedback_lcmt::REPEATED_PDO;
    return;
  }

  std::copy_n(payload, last_reply.size(), last_reply.begin());
  _seenReply[leg] = true;
  _message.feedback_code[index] = code;
  _message.feedback_scaled[index] = scaled;
  _message.q[index] = q;
  _message.qd[index] = qd;
  _message.observed_utime[index] = _message.cycle_utime;
  _message.status[index] = motor_feedback_lcmt::PDO_CHANGED;
}

const motor_feedback_lcmt& MotorFeedback::withCommands(const TiBoardCommand* commands) {
  for (int leg = 0; leg < kMotorFeedbackLegs; ++leg) {
    std::copy_n(commands[leg].q_des, kMotorFeedbackJointsPerLeg,
                _message.q_des + leg * kMotorFeedbackJointsPerLeg);
  }
  return _message;
}

bool MotorFeedbackQueue::push(const motor_feedback_lcmt& message) {
  const auto write = _write.load(std::memory_order_relaxed);
  if (write - _read.load(std::memory_order_acquire) == kCapacity) {
    return false;
  }

  _messages[write % kCapacity] = message;
  _write.store(write + 1, std::memory_order_release);
  return true;
}

bool MotorFeedbackQueue::pop(motor_feedback_lcmt& message) {
  const auto read = _read.load(std::memory_order_relaxed);
  if (read == _write.load(std::memory_order_acquire)) {
    return false;
  }

  message = _messages[read % kCapacity];
  _read.store(read + 1, std::memory_order_release);
  return true;
}

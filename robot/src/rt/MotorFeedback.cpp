#include "rt/MotorFeedback.h"

#include <algorithm>
#include <iomanip>
#include <limits>
#include <sstream>

#include "SimUtilities/ti_boardcontrol.h"

MotorFeedback::MotorFeedback() {
  for (int index = 0; index < kMotorFeedbackJointCount; ++index) {
    _sample.message.feedback_code[index] = -1;
    _sample.message.feedback_scaled[index] = std::numeric_limits<float>::quiet_NaN();
    _sample.message.q[index] = std::numeric_limits<float>::quiet_NaN();
    _sample.message.qd[index] = std::numeric_limits<float>::quiet_NaN();
  }
}

void MotorFeedback::beginCycle(int64_t utime, bool receive_ok) {
  _receiveOk = receive_ok;
  ++_sample.message.cycle_seq;
  _sample.message.cycle_utime = utime;
  for (int index = 0; index < kMotorFeedbackJointCount; ++index) {
    _sample.message.status[index] = _sample.message.feedback_code[index] < 0
        ? motor_feedback_lcmt::NEVER_RECEIVED : motor_feedback_lcmt::CACHED;
  }
}

void MotorFeedback::observe(int leg, int joint, const uint8_t* payload,
                            uint16_t code, float scaled, float motor_q, float q, float qd) {
  if (!_receiveOk) {
    return;
  }

  const int index = leg * kMotorFeedbackJointsPerLeg + joint;
  auto& last_reply = _lastReply[leg];
  if (_seenReply[leg] && std::equal(last_reply.begin(), last_reply.end(), payload)) {
    _sample.message.status[index] = motor_feedback_lcmt::REPEATED_PDO;
    return;
  }

  std::copy_n(payload, last_reply.size(), last_reply.begin());
  _seenReply[leg] = true;
  _sample.message.feedback_code[index] = code;
  _sample.message.feedback_scaled[index] = scaled;
#if ECAT_ENABLE_MOTOR_FEEDBACK_LOG
  _sample.motor_q[index] = motor_q;
#else
  (void)motor_q;
#endif
  _sample.message.q[index] = q;
  _sample.message.qd[index] = qd;
  _sample.message.observed_utime[index] = _sample.message.cycle_utime;
  _sample.message.status[index] = motor_feedback_lcmt::PDO_CHANGED;
}

const MotorFeedbackSample& MotorFeedback::withCommands(const TiBoardCommand* commands) {
  for (int leg = 0; leg < kMotorFeedbackLegs; ++leg) {
    std::copy_n(commands[leg].q_des, kMotorFeedbackJointsPerLeg,
                _sample.message.q_des + leg * kMotorFeedbackJointsPerLeg);
  }
  return _sample;
}

bool MotorFeedbackQueue::push(const MotorFeedbackSample& sample) {
  const auto write = _write.load(std::memory_order_relaxed);
  if (write - _read.load(std::memory_order_acquire) == kCapacity) {
    return false;
  }

  _samples[write % kCapacity] = sample;
  _write.store(write + 1, std::memory_order_release);
  return true;
}

bool MotorFeedbackQueue::pop(MotorFeedbackSample& sample) {
  const auto read = _read.load(std::memory_order_relaxed);
  if (read == _write.load(std::memory_order_acquire)) {
    return false;
  }

  sample = _samples[read % kCapacity];
  _read.store(read + 1, std::memory_order_release);
  return true;
}

#if ECAT_ENABLE_MOTOR_FEEDBACK_LOG
std::string MotorFeedbackDisplay::formatIfDue(const MotorFeedbackSample& sample,
                                              Clock::time_point now) {
  if (now < _nextPrint) {
    return {};
  }
  _nextPrint = now + std::chrono::seconds(1);

  constexpr double kRadToDeg = 180.0 / 3.14159265358979323846;
  constexpr const char* legs[] = {"FR", "FL", "RR", "RL"};
  const auto& message = sample.message;
  std::ostringstream table;
  table << "[EtherCAT] Motor Feedback (deg)\n"
        << "       |       原始电机角度        |      补偿后关节角度\n"
        << "       |     Abad      Hip     Knee|     Abad      Hip     Knee\n"
        << std::fixed << std::setprecision(2);
  for (int leg = 0; leg < kMotorFeedbackLegs; ++leg) {
    table << "  " << legs[leg] << "   ";
    for (const float* angles : {sample.motor_q.data(), message.q}) {
      table << '|';
      for (int joint = 0; joint < kMotorFeedbackJointsPerLeg; ++joint) {
        const int i = leg * kMotorFeedbackJointsPerLeg + joint;
        table << std::setw(9);
        if (message.status[i] == motor_feedback_lcmt::NEVER_RECEIVED ||
            message.cycle_utime - message.observed_utime[i] >= 1000000) {
          table << "--";
        } else {
          table << angles[i] * kRadToDeg;
        }
      }
    }
    table << '\n';
  }
  return table.str();
}
#endif

#include <lcm/lcm-cpp.hpp>

#include <array>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <iostream>
#include <vector>

#include "Controllers/LegController.h"
#include "Dynamics/MiniCheetah.h"
#include "rt/MotorFeedback.h"
#include "rt/mit_motor_protocol.h"
#include "rt/rt_ethercat.h"

namespace {
using Message = motor_feedback_lcmt;
using Input = std::array<uint8_t, 300>;

void check(bool passed, const char* description) {
  if (!passed) {
    std::cerr << description << '\n';
    std::exit(1);
  }
}

void expectNear(float actual, float expected, const char* description) {
  check(std::abs(actual - expected) < 1e-5f, description);
}

void setReply(Input& image, int can_channel, uint8_t motor_id,
              uint16_t position, uint16_t velocity, uint16_t feedback) {
  auto* channel = image.data() + (can_channel - 1) * 75;
  channel[4] = 6;
  channel[5] = motor_id;
  channel[6] = position >> 8;
  channel[7] = position & 0xff;
  channel[8] = velocity >> 4;
  channel[9] = ((velocity & 0x0f) << 4) | (feedback >> 8);
  channel[10] = feedback & 0xff;
}

struct Subscription {
  Message received{};
  int calls = 0;

  void handle(const lcm::ReceiveBuffer*, const std::string&, const Message* message) {
    received = *message;
    ++calls;
  }
};

void runController(const TiBoardData* board, SpiCommand& output,
                   leg_control_data_lcmt& leg_data, leg_control_command_lcmt& leg_command) {
  auto quadruped = buildMiniCheetah<float>();
  LegController<float> controller(quadruped);
  SpiData data{};
  for (int leg = 0; leg < 4; ++leg) {
    data.q_abad[leg] = board[leg].q[0];
    data.q_hip[leg] = board[leg].q[1];
    data.q_knee[leg] = board[leg].q[2];
    data.qd_abad[leg] = board[leg].dq[0];
    data.qd_hip[leg] = board[leg].dq[1];
    data.qd_knee[leg] = board[leg].dq[2];
  }
  controller.updateData(&data);
  controller.setEnabled(true);
  for (auto& command : controller.commands) {
    command.qDes.setConstant(0.5f);
    command.qdDes.setConstant(1.f);
    command.tauFeedForward.setConstant(0.25f);
    command.kpJoint.diagonal().setConstant(3.f);
    command.kdJoint.diagonal().setConstant(0.2f);
  }
  controller.updateCommand(&output);
  controller.setLcm(&leg_data, &leg_command);
}

template <typename T>
std::vector<uint8_t> encode(const T& message) {
  std::vector<uint8_t> bytes(message.getEncodedSize());
  check(message.encode(bytes.data(), 0, bytes.size()) == message.getEncodedSize(),
        "message encode failed");
  return bytes;
}

template <typename T>
void writeEvent(lcm::LogFile& log, const char* channel, int64_t utime, const T& message) {
  auto bytes = encode(message);
  lcm::LogEvent event{};
  event.channel = channel;
  event.timestamp = utime;
  event.data = bytes.data();
  event.datalen = bytes.size();
  check(log.writeEvent(&event) == 0, "fixture write failed");
}
}  // namespace

int main(int argc, char* argv[]) {
  constexpr int16_t codes[12] = {0, 2047, 4095, 101, 2099, 3900,
                                 847, 1199, 2299, 3062, 4090, 17};
  const float signs[12] = {-1, -1, -1, -1, 1, 1, 1, -1, -1, 1, 1, 1};
  const float pi = 3.14159265358979323846f;
  const float offsets[12] = {0.f, pi / 2.f - 0.08f, 2.52f,
                             0.f, -pi / 2.f + 0.08f, -2.52f,
                             0.f, -pi / 2.f + 0.08f, 2.52f,
                             0.f, pi / 2.f - 0.08f, -2.52f};
  constexpr int64_t start = 1700000000000000;

  MotorFeedback feedback;
  MotorFeedbackQueue queue;
  TiBoardData board[4]{}, cache[4]{}, control_board[4]{}, control_cache[4]{};
  TiBoardCommand commands[4]{};
  for (int leg = 0; leg < 4; ++leg) {
    for (int joint = 0; joint < 3; ++joint) {
      commands[leg].q_des[joint] = 0.125f * (leg * 3 + joint);
    }
  }

  lcm::LCM lcm("memq://");
  check(lcm.good(), "LCM memory transport unavailable");
  Subscription subscription;
  check(lcm.subscribe(kMotorFeedbackChannel, &Subscription::handle, &subscription),
        "subscribe failed");

  MotorFeedbackSample sample;
  auto runCycle = [&](const Input& image, int64_t utime, bool receive_ok) {
    const int prior_calls = subscription.calls;
    feedback.beginCycle(utime, receive_ok);
    rt_ethercat_decode_input(image.data(), image.size(), cache, board, &feedback);
    rt_ethercat_decode_input(image.data(), image.size(), control_cache, control_board, nullptr);
    check(queue.push(feedback.withCommands(commands)), "enqueue failed");
    check(queue.pop(sample), "dequeue failed");
    check(lcm.publish(kMotorFeedbackChannel, &sample.message) == 0 &&
              lcm.handleTimeout(100) > 0 && subscription.calls == prior_calls + 1,
          "LCM subscription did not decode the published message");
    check(subscription.received.cycle_utime == utime, "cycle timestamp mismatch");
    return subscription.received;
  };

  Input image{};
  const auto initial = runCycle(image, start, true);
#if ECAT_ENABLE_MOTOR_FEEDBACK_LOG
  MotorFeedbackDisplay display;
  const MotorFeedbackDisplay::Clock::time_point now{};
  check(display.formatIfDue(sample, now).find("FR   |       --       --       --|       --") !=
            std::string::npos, "missing motor and joint angles must not appear as zero");
#endif
  for (int i = 0; i < 12; ++i) {
    check(initial.status[i] == Message::NEVER_RECEIVED && initial.feedback_code[i] == -1 &&
              initial.observed_utime[i] == 0 && std::isnan(initial.q[i]) &&
              std::isnan(initial.qd[i]) && std::isnan(initial.feedback_scaled[i]),
          "initial feedback must explicitly indicate missing samples");
  }

  for (int joint = 0; joint < 3; ++joint) {
    for (int leg = 0; leg < 4; ++leg) {
      const int i = leg * 3 + joint;
      setReply(image, leg + 1, joint + 1, 32768 + i * 451, 2048 + i * 37, codes[i]);
    }
    const auto message = runCycle(image, start + (joint + 1) * 1000, true);
    for (int i = 0; i < 12; ++i) {
      if (i % 3 == joint) {
        check(message.status[i] == Message::PDO_CHANGED &&
                  message.observed_utime[i] == message.cycle_utime &&
                  message.feedback_code[i] == codes[i],
              "reply mapped to wrong joint or code");
      } else {
        const auto status = i % 3 < joint ? Message::CACHED : Message::NEVER_RECEIVED;
        check(message.status[i] == status, "rotation must retain per-joint status");
      }
      expectNear(message.q_des[i], 0.125f * i, "bridge target order mismatch");
    }
  }

  const auto all = subscription.received;
  for (int i = 0; i < 12; ++i) {
    const float p = (32768 + i * 451) * 25.f / 65535.f - 12.5f;
#if ECAT_ENABLE_MOTOR_FEEDBACK_LOG
    expectNear(sample.motor_q[i], p, "raw motor angle must precede offset and sign");
#endif
    const float v = (2048 + i * 37) * 60.f / 4095.f - 30.f;
    check(all.feedback_code[i] == codes[i], "cached raw code mismatch");
    expectNear(all.feedback_scaled[i], codes[i] * 64.f / 4095.f - 32.f,
               "signed feedback mapping mismatch");
    expectNear(all.q[i], (p - offsets[i]) * signs[i], "joint angle direction mismatch");
    expectNear(all.qd[i], v * signs[i], "joint velocity direction mismatch");
  }

#if ECAT_ENABLE_MOTOR_FEEDBACK_LOG
  check(display.formatIfDue(sample, now + std::chrono::milliseconds(999)).empty(),
        "motor display must not print twice within a second");
  const auto table = display.formatIfDue(sample, now + std::chrono::seconds(1));
  check(table.find("[EtherCAT] Motor Feedback (deg)") == 0 &&
            table.find("FR   |     0.01     9.87    19.73|    -0.01    75.55   124.66") !=
                std::string::npos &&
            table.find("RL   |    88.73    98.59   108.44|    88.73    13.17   252.83") !=
                std::string::npos, "wrong motor/joint columns, degrees or leg order");
  std::cout << table;
  auto stale = sample;
  stale.message.cycle_utime += 1000000;
  check(display.formatIfDue(stale, now + std::chrono::seconds(2)).find("RL   |       --") !=
            std::string::npos, "stale angles must be marked unavailable");
  const float last_motor_q = sample.motor_q[11];
#endif

  image[3 * 75 + 4] = 0; // Back-left reply absent.
  image[2 * 75 + 3] = 42; // Back-right diagnostic frame.
  image[1 * 75 + 5] = 7; // Front-left unknown motor ID.
  auto missed = runCycle(image, start + 4000, true);
  check(missed.status[2] == Message::REPEATED_PDO &&
            missed.observed_utime[2] == all.observed_utime[2],
        "identical PDO must retain the prior observation time");
  for (int i : {5, 8, 11}) {
    check(missed.status[i] == Message::CACHED && missed.feedback_code[i] == codes[i] &&
              missed.observed_utime[i] == all.observed_utime[i],
          "missing, diagnostic or invalid frames must use cached feedback");
  }

  setReply(image, 4, 3, 32999, 1900, 777);
  auto failed = runCycle(image, start + 5000, false);
  check(failed.status[11] == Message::CACHED && failed.feedback_code[11] == codes[11],
        "failed receive must retain cache");
#if ECAT_ENABLE_MOTOR_FEEDBACK_LOG
  expectNear(sample.motor_q[11], last_motor_q, "failed receive must retain raw angle");
#endif
  auto recovered = runCycle(image, start + 6000, true);
  check(recovered.status[11] == Message::PDO_CHANGED && recovered.feedback_code[11] == 777 &&
            recovered.observed_utime[11] == start + 6000 && recovered.cycle_seq == 7,
        "first valid cycle after receive failure must update feedback");

  SpiCommand with_telemetry{}, without_telemetry{};
  leg_control_data_lcmt leg_data{}, control_leg_data{};
  leg_control_command_lcmt leg_command{}, control_leg_command{};
  runController(board, with_telemetry, leg_data, leg_command);
  runController(control_board, without_telemetry, control_leg_data, control_leg_command);
  check(encode(leg_data) == encode(control_leg_data) &&
            encode(leg_command) == encode(control_leg_command) &&
            std::memcmp(&with_telemetry, &without_telemetry, sizeof(SpiCommand)) == 0,
        "telemetry must not change the legacy state, estimates or commands");
  for (int i = 0; i < 12; ++i) {
    expectNear(leg_data.tau_est[i], 0.25f + 3.f * (0.5f - leg_data.q[i]) +
                                      0.2f * (1.f - leg_data.qd[i]),
               "legacy torque estimate must remain feedforward plus PD");
  }

  uint8_t packed[8]{};
  mit_motor_protocol::pack_control_command(with_telemetry.q_des_abad[0],
      with_telemetry.qd_des_abad[0], with_telemetry.kp_abad[0],
      with_telemetry.kd_abad[0], with_telemetry.tau_abad_ff[0], packed);
  uint8_t control_packed[8]{};
  mit_motor_protocol::pack_control_command(without_telemetry.q_des_abad[0],
      without_telemetry.qd_des_abad[0], without_telemetry.kp_abad[0],
      without_telemetry.kd_abad[0], without_telemetry.tau_abad_ff[0], control_packed);
  check(std::memcmp(packed, control_packed, sizeof(packed)) == 0,
        "CAN command payload changed");

  for (int i = 0; i < 256; ++i) {
    sample.message.cycle_seq = i;
    check(queue.push(sample), "queue filled before capacity");
  }
  check(!queue.push(sample), "queue must drop an overflowing cycle");
  for (int i = 0; i < 256; ++i) {
    MotorFeedbackSample next;
    check(queue.pop(next) && next.message.cycle_seq == i, "queue lost its publish order");
  }

  if (argc == 2) {
    lcm::LogFile fixture(argv[1], "w");
    check(fixture.good(), "cannot create fixture log");
    writeEvent(fixture, "leg_control_command", start + 500, leg_command);
    writeEvent(fixture, "leg_control_data", start + 2000, leg_data);
    writeEvent(fixture, kMotorFeedbackChannel, start + 4500, all);
    writeEvent(fixture, "leg_control_data", start + 5000, leg_data);
    auto late = subscription.received;
    late.cycle_utime = start + 30000;
    writeEvent(fixture, kMotorFeedbackChannel, start + 31000, late);
  }

  std::cout << "LCM hashes | motor_feedback " << Message::getHash()
            << " | leg_control_command " << leg_control_command_lcmt::getHash()
            << " | leg_control_data " << leg_control_data_lcmt::getHash() << '\n';
}

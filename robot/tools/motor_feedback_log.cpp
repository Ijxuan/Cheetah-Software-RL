#include <lcm/lcm-cpp.hpp>

#include <algorithm>
#include <iterator>
#include <iomanip>
#include <iostream>
#include <limits>
#include <string>
#include <vector>

#include "leg_control_command_lcmt.hpp"
#include "leg_control_data_lcmt.hpp"
#include "rt/MotorFeedback.h"

namespace {
constexpr char kDefaultUrl[] = "udpm://239.255.76.67:7667?ttl=255";
constexpr char kCommandChannel[] = "leg_control_command";
constexpr char kDataChannel[] = "leg_control_data";
constexpr int64_t kMatchToleranceUs = 10000;

struct LegacySample {
  int64_t utime;
  std::array<float, kMotorFeedbackJointCount> values;
};

using History = std::vector<LegacySample>;

template <typename Message>
bool readLegacy(const lcm::LogEvent& event,
                float (Message::*field)[kMotorFeedbackJointCount], History& history) {
  Message message;
  if (message.decode(event.data, 0, event.datalen) < 0) {
    return false;
  }

  LegacySample sample{};
  sample.utime = event.timestamp;
  std::copy_n(message.*field, sample.values.size(), sample.values.begin());
  history.push_back(sample);
  return true;
}

const LegacySample* match(const History& history, int64_t utime) {
  const auto next = std::upper_bound(history.begin(), history.end(), utime,
      [](int64_t time, const LegacySample& sample) { return time < sample.utime; });
  if (next == history.begin()) {
    return nullptr;
  }
  const auto& sample = *std::prev(next);
  return utime - sample.utime <= kMatchToleranceUs ? &sample : nullptr;
}

void printHeader() {
  std::cout << "cycle_seq,cycle_utime,joint_id,joint,feedback_status,observed_utime,"
               "feedback_age_us,feedback_code,feedback_scaled,q_rad,qd_rad_s,"
               "bridge_q_des_rad,legacy_q_des_rad,legacy_cmd_age_us,"
               "legacy_tau_est,legacy_data_age_us\n";
}

void printLegacy(const LegacySample* sample, int index, int64_t utime) {
  if (sample) {
    std::cout << sample->values[index] << ',' << utime - sample->utime;
  } else {
    std::cout << ',';
  }
}

void printRows(const motor_feedback_lcmt& message, const LegacySample* command,
               const LegacySample* data) {
  const char* names[] = {"FR_abad", "FR_hip", "FR_knee", "FL_abad", "FL_hip", "FL_knee",
                         "RR_abad", "RR_hip", "RR_knee", "RL_abad", "RL_hip", "RL_knee"};
  for (int index = 0; index < kMotorFeedbackJointCount; ++index) {
    const auto observed = message.observed_utime[index];
    std::cout << message.cycle_seq << ',' << message.cycle_utime << ',' << index << ','
              << names[index] << ',' << static_cast<int>(message.status[index]) << ','
              << observed << ',';
    if (observed) {
      std::cout << message.cycle_utime - observed;
    }
    std::cout << ',' << message.feedback_code[index] << ',' << message.feedback_scaled[index]
              << ',' << message.q[index] << ',' << message.qd[index] << ',' << message.q_des[index]
              << ',';
    printLegacy(command, index, message.cycle_utime);
    std::cout << ',';
    printLegacy(data, index, message.cycle_utime);
    std::cout << '\n';
  }
}

int readLog(const char* path) {
  lcm::LogFile log(path, "r");
  lcm::LogFile feedback_log(path, "r");
  if (!log.good() || !feedback_log.good()) {
    std::cerr << "Cannot open log: " << path << '\n';
    return 1;
  }

  History commands, data;
  while (const auto* event = log.readNextEvent()) {
    bool decoded = true;
    if (event->channel == kCommandChannel) {
      decoded = readLegacy(*event, &leg_control_command_lcmt::q_des, commands);
    } else if (event->channel == kDataChannel) {
      decoded = readLegacy(*event, &leg_control_data_lcmt::tau_est, data);
    }
    if (!decoded) {
      std::cerr << "Invalid message on " << event->channel << " at event "
                << event->eventnum << '\n';
      return 1;
    }
  }

  const auto by_time = [](const LegacySample& a, const LegacySample& b) {
    return a.utime < b.utime;
  };
  std::stable_sort(commands.begin(), commands.end(), by_time);
  std::stable_sort(data.begin(), data.end(), by_time);
  printHeader();
  while (const auto* event = feedback_log.readNextEvent()) {
    if (event->channel == kMotorFeedbackChannel) {
      motor_feedback_lcmt message;
      if (message.decode(event->data, 0, event->datalen) < 0) {
        std::cerr << "Invalid motor_feedback at event " << event->eventnum << '\n';
        return 1;
      }
      printRows(message, match(commands, message.cycle_utime),
                match(data, message.cycle_utime));
    }
  }
  return std::cout ? 0 : 1;
}

struct LivePrinter {
  void handle(const lcm::ReceiveBuffer*, const std::string&, const motor_feedback_lcmt* message) {
    printRows(*message, nullptr, nullptr);
    std::cout.flush();
  }
};

int subscribe(const char* url) {
  lcm::LCM connection(url);
  LivePrinter printer;
  if (!connection.good() ||
      !connection.subscribe(kMotorFeedbackChannel, &LivePrinter::handle, &printer)) {
    std::cerr << "Cannot subscribe to motor_feedback on " << url << '\n';
    return 1;
  }

  printHeader();
  std::cout.flush();
  while (connection.handle() == 0 && std::cout) {
  }
  return 1;
}
}  // namespace

int main(int argc, char* argv[]) {
  std::cout << std::setprecision(std::numeric_limits<float>::max_digits10);
  if (argc == 3 && std::string(argv[1]) == "read") {
    return readLog(argv[2]);
  }
  if ((argc == 2 || argc == 3) && std::string(argv[1]) == "subscribe") {
    return subscribe(argc == 3 ? argv[2] : kDefaultUrl);
  }
  std::cerr << "Usage: motor_feedback_log read LOG | motor_feedback_log subscribe [LCM_URL]\n";
  return 2;
}

#include "FSM_States/RapidRLPolicyRunner.h"
#include "FSM_States/RapidRLTelemetry.h"

#include <algorithm>
#include <chrono>
#include <iostream>
#include <string>

#define CHECK(x) do { if (!(x)) { std::cerr << "Failed: " #x << " line " << __LINE__ << '\n'; return 1; } } while (0)

struct Receiver {
  rl_onnx_trace_lcmt trace{};
  rl_robot_state_lcmt state{};
  void onTrace(const lcm::ReceiveBuffer*, const std::string&, const rl_onnx_trace_lcmt* msg) {
    trace = *msg;
  }
  void onState(const lcm::ReceiveBuffer*, const std::string&, const rl_robot_state_lcmt* msg) {
    state = *msg;
  }
};

int main() {
  using namespace rapid_rl;
  using Runner = OnnxPolicyRunner;
  TelemetryQueue<int, 3> queue;
  int x = 0;
  CHECK(queue.push(1) && queue.push(2) && !queue.push(3));
  CHECK(queue.pop(x) && x == 1 && queue.push(4));
  CHECK(queue.pop(x) && x == 2 && queue.pop(x) && x == 4 && !queue.pop(x));

  Runner plain, logged;
  CHECK(plain.load() && logged.load());
  Runner::Vec12f last = Runner::Vec12f::Zero();
  const Runner::Vec3f gravity(0, 0, -1), omega(0.1f, 0.2f, -0.3f);
  Eigen::Matrix<float, kObsDim, 1> expected = Eigen::Matrix<float, kObsDim, 1>::Zero();
  rl_onnx_trace_lcmt trace{};
  std::string error;
  for (int i = 0; i < 128; ++i) {
    const Runner::Vec3f cmd(0.003f*i, 0, 0);
    const Runner::Vec12f q = DefaultJointPositionPolicyOrder();
    const Runner::Vec12f qd = Runner::Vec12f::Constant(i * .01f);
    if (i == 65) {
      plain.resetObservationHistory();
      logged.resetObservationHistory();
      expected.setZero();
      last.setZero();
    }
    Runner::Vec12f a, b, qa, qb;
    CHECK(plain.infer(omega, gravity, cmd, q, qd, last, &a, &qa, nullptr, &error));
    CHECK(logged.observe(omega, gravity, cmd, q, qd, last, &error));
    CHECK(logged.inferFromHistory(&b, &qb, nullptr, &error, &trace));
    CHECK(a == b && qa == qb);
    expected.tail<225>() = expected.head<225>().eval();
    expected.head<45>() = BuildOneStepObservationPolicyOrder(omega, gravity, cmd, q, qd, last);
    CHECK(std::equal(trace.input, trace.input + kObsDim, expected.data()));
    CHECK(ClipPolicyAction(Eigen::Map<Runner::Vec12f>(trace.raw_action)) == a);
    CHECK(trace.run_start_us > 0 && trace.run_end_us >= trace.run_start_us);
    last = a;
  }
  CHECK(trace.getEncodedSize() < 1440);
  lcm::LCM bus("memq://");
  CHECK(bus.good());
  Receiver rx;
  bus.subscribe("rl_onnx_trace", &Receiver::onTrace, &rx);
  bus.subscribe("rl_robot_state", &Receiver::onState, &rx);
  {
    TelemetryPublisher pub(bus);
    CHECK(pub.start());
    rl_robot_state_lcmt state{};
    state.sequence = 19;
    pub.submit(state);
    trace.sequence = 23;
    pub.submit(trace);
  }
  CHECK(bus.handleTimeout(100) > 0 && bus.handleTimeout(100) > 0);
  CHECK(rx.state.sequence == 19 && rx.trace.sequence == 23);
  CHECK(rx.trace.publish_us >= trace.run_end_us && rx.trace.publish_unix_us > 0);
  CHECK(rx.trace.queue_drops == 0 && rx.trace.publish_errors == 0);
  CHECK(std::equal(trace.input, trace.input + kObsDim, rx.trace.input));
  CHECK(std::equal(trace.raw_action, trace.raw_action + kActionDim, rx.trace.raw_action));
  std::cout << "128 identical action/target pairs, " << trace.getEncodedSize() << " bytes/frame\n";
  return 0;
}

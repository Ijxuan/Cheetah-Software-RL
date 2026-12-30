/*=================== legged_gym RL Joint PD Bridge ===================*/

#include "FSM_State_RLJointPD.h"

#include <algorithm>
#include <cmath>
#include <iostream>

#include <Configuration.h>
#include <rt/rt_rc_interface.h>
#include "RapidRLBuildConfig.h"
#include "Utilities/utilities.h"
#include "main_helper.h"

namespace {

// 策略以 rapid_rl::kPolicyDt 的周期运行；此处换算为单调时钟的微秒，
// 避免策略推理受系统时间校正影响。
constexpr int64_t kPolicyDtUs =
    static_cast<int64_t>(rapid_rl::kPolicyDt * 1000000.0f);
// 发布只读 RL 调试状态的周期；与策略周期保持一致。
constexpr int64_t kStatePublishDtUs =
    static_cast<int64_t>(rapid_rl::kStatePublishDt * 1000000.0f);
// 单次推理超过 100 ms 视为控制失效，立即关闭 RL 输出。
constexpr int64_t kPolicyTimeoutUs = 100000;
// 慢推理告警的限频周期，避免控制台被重复日志淹没。
constexpr int64_t kPolicyWarningPeriodUs = 500000;
// 相邻两次策略输出对应的关节目标最多变化 0.80 rad，只做限幅而不急停。
constexpr float kMaxTargetDeltaPerPolicyStep = 0.80f;
// 新目标与实测角偏差超过 1.20 rad 时仅统计并告警，不裁剪偏差或急停。
constexpr float kMaxTargetCurrentError = 1.20f;
// 每个关节恢复正常时汇报连续超限段；持续超限每 50 个策略帧汇报一次。
constexpr uint64_t kTargetErrorReportFrames = 50;
// 策略关节顺序中 abad（外展）关节的允许目标角范围，单位 rad。
constexpr float kMinAbad = -1.5f;
constexpr float kMaxAbad = 1.5f;
// 策略关节顺序中 hip/thigh（髋/大腿）关节的允许目标角范围，单位 rad。
constexpr float kMinHip = -5.0f;
constexpr float kMaxHip = 5.0f;
// 策略关节顺序中 knee/calf（膝/小腿）关节的允许目标角范围，单位 rad。
constexpr float kMinKnee = -3.0f;
constexpr float kMaxKnee = 3.0f;
// 机身 roll 或 pitch 超过 45 度即急停；yaw 不参与该安全判断。
constexpr float kMaxRollPitchDeg = 45.0f;
constexpr float kMaxRollPitchRad =
    kMaxRollPitchDeg * static_cast<float>(M_PI) / 180.0f;

// 返回不受系统时间调整影响的单调微秒时间，供策略节拍和超时判断共用。
int64_t monotonicTimeUs() {
  struct timespec now;
  clock_gettime(CLOCK_MONOTONIC, &now);
  return static_cast<int64_t>(now.tv_sec) * 1000000LL +
         static_cast<int64_t>(now.tv_nsec) / 1000LL;
}

// infer() 返回毫秒；转换为微秒后与硬超时阈值比较。
bool shouldHardStopForInference(float inference_time_ms) {
  return inference_time_ms * 1000.0f > static_cast<float>(kPolicyTimeoutUs);
}

// policy_index 的每三个元素是一条腿，故 index % 3 分别对应
// abad、hip/thigh、knee/calf 三种关节。
float jointLowerLimit(int policy_index) {
  const int joint = policy_index % 3;
  if (joint == 0) return kMinAbad;
  if (joint == 1) return kMinHip;
  return kMinKnee;
}

float jointUpperLimit(int policy_index) {
  const int joint = policy_index % 3;
  if (joint == 0) return kMaxAbad;
  if (joint == 1) return kMaxHip;
  return kMaxKnee;
}

// 仿真 GUI 的通用参数表不限制数值范围。非法增益不能写到关节 PD，
// 因此 NaN、Inf 或负值会回退到已验证的 simulator profile 默认值。
float simulationPdGainOrFallback(double requested_gain, float fallback_gain) {
  const float gain = static_cast<float>(requested_gain);
  return std::isfinite(gain) && gain >= 0.0f ? gain : fallback_gain;
}

}  // namespace

template <typename T>
FSM_State_RLJointPD<T>::FSM_State_RLJointPD(
    ControlFSMData<T>* _controlFSMData)
    : FSM_State<T>(_controlFSMData, FSM_StateName::RL_JOINT_PD,
                   "RL_JOINT_PD"),
      _stateLCM(getLcmUrl(255)) {
  std::cout << "!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!"
            << std::endl;
  std::cout << "Setup legged_gym ONNX Runtime Joint PD" << std::endl;
  std::cout << "!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!"
            << std::endl;

  _lastActionPolicy.setZero();
  _defaultQRobot = rapid_rl::PolicyToRobotOrder(
      rapid_rl::DefaultJointPositionPolicyOrder());
  _lastTargetQRobot = _defaultQRobot;

  _pdGainProfile = rapid_rl::RuntimePdGainProfile(gMasterConfig.simulated);
  const auto abad_gains =
      rapid_rl::JointPdGainsForProfile(_pdGainProfile, 0);
  const auto thigh_gains =
      rapid_rl::JointPdGainsForProfile(_pdGainProfile, 1);
  const auto calf_gains =
      rapid_rl::JointPdGainsForProfile(_pdGainProfile, 2);
  std::cout << "[LeggedGymRL] PD gain profile: "
            << rapid_rl::PdGainProfileName(_pdGainProfile)
            << ", Kp=[" << abad_gains.kp << ", " << thigh_gains.kp << ", "
            << calf_gains.kp << "], Kd=[" << abad_gains.kd << ", "
            << thigh_gains.kd << ", " << calf_gains.kd << "]" << std::endl;

  if (rapid_rl::build_config::kDebugLcmState && !_telemetry.start()) {
    std::cout << "[LeggedGymRL] WARNING: failed to initialize debug LCM"
              << std::endl;
  }

  _onnxRunner.reset(new rapid_rl::OnnxPolicyRunner());
  _policyReady = _onnxRunner->load();
  if (!_policyReady) {
    std::cout << "[LeggedGymRL] ERROR: failed to load ONNX Runtime policy: "
              << _onnxRunner->error() << std::endl;
    return;
  }
  std::cout << "[LeggedGymRL] Loaded ONNX Runtime policy: "
            << _onnxRunner->policyPath() << std::endl;
  std::cout << "[LeggedGymRL] Shapes: input "
            << _onnxRunner->inputShape() << ", action "
            << _onnxRunner->actionShape() << std::endl;
  std::cout << "[LeggedGymRL] ONNX Runtime CPU threads: "
            << rapid_rl::build_config::kOnnxNumThreads << std::endl;
}

template <typename T>
FSM_State_RLJointPD<T>::~FSM_State_RLJointPD() {}

template <typename T>
void FSM_State_RLJointPD<T>::requestEmergencyStop() {
  _emergencyStop = true;
  // Stop this control cycle before RobotRunner reads RC OFF on the next one.
  this->_data->_legController->setEnabled(false);
  request_rc_off();
  // Also leave RL when RC input is disabled (e.g. simulator GUI control).
  this->_data->controlParameters->control_mode = K_PASSIVE;
}

template <typename T>
void FSM_State_RLJointPD<T>::onEnter() {
  std::cout << "!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!"
            << std::endl;
  std::cout << "Start legged_gym ONNX Runtime Joint PD" << std::endl;
  std::cout << "!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!"
            << std::endl;

  this->nextStateName = this->stateName;
  this->transitionData.zero();

  _stateSequence = 0;
  _lastStatePublishTimeUs = 0;
  _lastPolicyRunTimeUs = 0;
  _lastPolicyWarningTimeUs = 0;
  _targetErrorCounts.fill(0);
  _targetErrorPeaks.fill(0.0f);
  _lastActionPolicy.setZero();
  _lastTargetQRobot = readRobotQ();
  if (!_lastTargetQRobot.allFinite() || _lastTargetQRobot.norm() < 1e-4f) {
    _lastTargetQRobot = _defaultQRobot;
  }

  for (int leg = 0; leg < 4; ++leg) {
    _preCommands[leg].zero();
  }
  if (_onnxRunner) {
    _onnxRunner->resetObservationHistory();
  }

  _emergencyStop = false;
  if (!_policyReady) {
    std::cout << "[LeggedGymRL] ONNX Runtime policy is not ready; refusing RL control"
              << std::endl;
    requestEmergencyStop();
  }
}

template <typename T>
void FSM_State_RLJointPD<T>::run() {
  const int64_t now_us = monotonicTimeUs();

  if (isOrientationUnsafe()) {
    if (!_emergencyStop) {
      const auto& rpy = this->_data->_stateEstimator->getResult().rpy;
      constexpr float kRadToDeg = 180.0f / static_cast<float>(M_PI);
      std::cout << "[LeggedGymRL] Orientation is unsafe; disabling RL bridge"
                << "; roll=" << rpy[0] * kRadToDeg << " deg"
                << (std::fabs(rpy[0]) > kMaxRollPitchRad ? " [EXCEEDED]" : "")
                << ", pitch=" << rpy[1] * kRadToDeg << " deg"
                << (std::fabs(rpy[1]) > kMaxRollPitchRad ? " [EXCEEDED]" : "")
                << ", limit=+/-" << kMaxRollPitchDeg << " deg"
                << std::endl;
    }
    requestEmergencyStop();
  }

  if (rapid_rl::build_config::kDebugLcmState &&
      now_us - _lastStatePublishTimeUs >= kStatePublishDtUs) {
    publishRobotState(now_us);
    _lastStatePublishTimeUs = now_us;
  }

  if (_emergencyStop) {
    this->_data->_legController->setEnabled(false);
    return;
  }

  const bool policy_due = now_us - _lastPolicyRunTimeUs >= kPolicyDtUs;
  if (policy_due) {
    if (rapid_rl::build_config::kDebugLcmState) {
      _trace = {};
      _trace.sequence = ++_traceSequence;
      _trace.state_sequence = _stateSequence;
      _trace.cycle_us = now_us;
      _trace.mode = static_cast<int32_t>(this->_data->controlParameters->control_mode);
      _trace.status = 1;
    }
    runOnnxPolicy(now_us);
    _lastPolicyRunTimeUs = now_us;
    if (rapid_rl::build_config::kDebugLcmState && _emergencyStop) {
      _telemetry.submit(_trace);
    }
  }
  if (_emergencyStop) {
    this->_data->_legController->setEnabled(false);
    return;
  }
  commandTarget(_lastTargetQRobot);
  if (rapid_rl::build_config::kDebugLcmState && policy_due) {
    _trace.target_written_us = monotonicTimeUs();
    const Vec12f applied = rapid_rl::RobotToPolicyOrder(_lastTargetQRobot);
    std::copy_n(applied.data(), rapid_rl::kActionDim, _trace.applied_q);
    _trace.status = 0;
    _telemetry.submit(_trace);
  }
}

template <typename T>
FSM_StateName FSM_State_RLJointPD<T>::checkTransition() {
  this->nextStateName = this->stateName;

  switch (static_cast<int>(this->_data->controlParameters->control_mode)) {
    case K_RL_JOINT_PD:
      break;

    case K_JOINT_PD:
      this->nextStateName = FSM_StateName::JOINT_PD;
      break;

    case K_IMPEDANCE_CONTROL:
      this->nextStateName = FSM_StateName::IMPEDANCE_CONTROL;
      this->transitionDuration = 1.0;
      break;

    case K_STAND_UP:
      this->nextStateName = FSM_StateName::STAND_UP;
      this->transitionDuration = 0.0;
      break;

    case K_PASSIVE:
      this->nextStateName = FSM_StateName::PASSIVE;
      this->transitionDuration = 0.0;
      break;

    case K_RECOVERY_STAND:
      this->nextStateName = FSM_StateName::RECOVERY_STAND;
      this->transitionDuration = 0.0;
      break;

    case K_BALANCE_STAND:
      this->nextStateName = FSM_StateName::BALANCE_STAND;
      this->transitionDuration = 0.0;
      break;

    case K_LOCOMOTION:
      this->nextStateName = FSM_StateName::LOCOMOTION;
      this->transitionDuration = 0.0;
      break;

    default:
      std::cout << "[LeggedGymRL] Bad transition request from " << K_RL_JOINT_PD
                << " to " << this->_data->controlParameters->control_mode
                << std::endl;
  }

  return this->nextStateName;
}

template <typename T>
TransitionData<T> FSM_State_RLJointPD<T>::transition() {
  this->transitionData.done = true;
  return this->transitionData;
}

template <typename T>
void FSM_State_RLJointPD<T>::onExit() {
  this->_data->_legController->setEnabled(false);
}

template <typename T>
void FSM_State_RLJointPD<T>::publishRobotState(int64_t now_us) {
  const Vec12f q_policy = rapid_rl::RobotToPolicyOrder(readRobotQ());
  const Vec12f qd_policy = rapid_rl::RobotToPolicyOrder(readRobotQd());
  const Vec3f command = readVelocityCommand();
  const Vec3f projected_gravity = readProjectedGravity();

  rl_robot_state_lcmt state;
  state.timestamp_us = now_us;
  state.sequence = ++_stateSequence;
  state.mode = static_cast<int32_t>(this->_data->controlParameters->control_mode);

  for (int i = 0; i < 3; ++i) {
    state.projected_gravity[i] = projected_gravity[i];
    state.command[i] = command[i];
  }

  for (int i = 0; i < rapid_rl::kActionDim; ++i) {
    state.q[i] = q_policy[i];
    state.qd[i] = qd_policy[i];
    state.last_action[i] = _lastActionPolicy[i];
  }

  _telemetry.submit(state);
}

template <typename T>
void FSM_State_RLJointPD<T>::commandTarget(const Vec12f& target_q_robot) {
  Mat3<float> kp = Mat3<float>::Zero();
  Mat3<float> kd = Mat3<float>::Zero();
  // 仅仿真允许 GUI 覆盖 RL 增益；实机始终保留经验证的 real-robot profile，
  // 避免通用 User Control Parameters 通道意外改变硬件关节增益。
  const bool use_simulation_gui_gains =
      _pdGainProfile == rapid_rl::PdGainProfile::kSimulator &&
      this->_data->userParameters != nullptr;
  for (int joint = 0; joint < 3; ++joint) {
    auto gains =
        rapid_rl::JointPdGainsForProfile(_pdGainProfile, joint);
    if (use_simulation_gui_gains) {
      // 每个低层控制回合重读一次，仿真界面修改后无需等待下一次 20 ms 策略推理。
      gains.kp = simulationPdGainOrFallback(
          this->_data->userParameters->rl_kp_joint[joint], gains.kp);
      gains.kd = simulationPdGainOrFallback(
          this->_data->userParameters->rl_kd_joint[joint], gains.kd);
    }
    kp(joint, joint) = gains.kp;
    kd(joint, joint) = gains.kd;
  }

  this->_data->_legController->setEnabled(true);

  for (int leg = 0; leg < 4; ++leg) {
    for (int joint = 0; joint < 3; ++joint) {
      const int idx = leg * 3 + joint;
      this->_data->_legController->commands[leg].qDes[joint] =
          target_q_robot[idx];
      this->_data->_legController->commands[leg].qdDes[joint] = 0.0f;
      this->_data->_legController->commands[leg].tauFeedForward[joint] = 0.0f;
    }
    this->_data->_legController->commands[leg].kpJoint = kp;
    this->_data->_legController->commands[leg].kdJoint = kd;
    _preCommands[leg] = this->_data->_legController->commands[leg];
  }
}

template <typename T>
bool FSM_State_RLJointPD<T>::runOnnxPolicy(int64_t now_us) {
  if (!_onnxRunner || !_onnxRunner->ready()) {
    std::cout << "[LeggedGymRL] ONNX Runtime policy is not ready; disabling RL"
              << std::endl;
    requestEmergencyStop();
    return false;
  }

  const Vec12f q_policy = rapid_rl::RobotToPolicyOrder(readRobotQ());
  const Vec12f qd_policy = rapid_rl::RobotToPolicyOrder(readRobotQd());
  const Vec3f base_angular_velocity = readBaseAngularVelocity();
  const Vec3f command = readVelocityCommand();
  const Vec3f projected_gravity = readProjectedGravity();

  auto* trace = rapid_rl::build_config::kDebugLcmState ? &_trace : nullptr;
  if (trace) {
    trace->command_source = this->_data->controlParameters->use_rc
        ? this->_data->_desiredStateCommand->rcCommand->rl_command_source : 3;
    std::copy_n(command.data(), 3, trace->command);
  }

  Vec12f action_policy;
  Vec12f target_policy;
  float inference_time_ms = 0.0f;
  std::string error;
  if (!_onnxRunner->infer(
          base_angular_velocity, projected_gravity, command, q_policy,
          qd_policy, _lastActionPolicy, &action_policy, &target_policy,
          &inference_time_ms, &error, trace)) {
    std::cout << "[LeggedGymRL] ONNX Runtime inference failed: " << error
              << std::endl;
    requestEmergencyStop();
    return false;
  }

  if (trace) {
    trace->inference_ms = inference_time_ms;
    std::copy_n(action_policy.data(), rapid_rl::kActionDim, trace->clipped_action);
    std::copy_n(target_policy.data(), rapid_rl::kActionDim, trace->requested_q);
  }
  rapid_rl::InferenceTimingSummary timing;
  if (_onnxRunner->timingSummary(&timing) &&
      (timing.count == 1 || timing.count == 50 || timing.count % 500 == 0)) {
    std::cout << "[LeggedGymRL] ONNX Runtime timing count=" << timing.count
              << " min/mean/p95/max=" << timing.min_ms << "/"
              << timing.mean_ms << "/" << timing.p95_ms << "/"
              << timing.max_ms << " ms" << std::endl;
  }

  if (shouldHardStopForInference(inference_time_ms)) {
    if (trace) trace->status = 2;
    std::cout << "[LeggedGymRL] ONNX Runtime inference exceeded hard timeout: "
              << inference_time_ms << " ms" << std::endl;
    requestEmergencyStop();
    return false;
  }
  if (inference_time_ms > rapid_rl::build_config::kMaxInferenceMs &&
      now_us - _lastPolicyWarningTimeUs > kPolicyWarningPeriodUs) {
    std::cout << "[LeggedGymRL] WARNING: ONNX Runtime inference took "
              << inference_time_ms << " ms" << std::endl;
    _lastPolicyWarningTimeUs = now_us;
  }

  const bool accepted = acceptPolicyOutput(action_policy, target_policy, true);
  if (trace && !accepted) trace->status = 3;
  return accepted;
}

template <typename T>
bool FSM_State_RLJointPD<T>::acceptPolicyOutput(
    const Vec12f& action_policy, const Vec12f& target_policy,
    bool stop_on_reject) {
  auto reject = [&](const std::string& reason) {
    std::cout << "[LeggedGymRL] Rejecting policy output: " << reason
              << std::endl;
    if (stop_on_reject) {
      requestEmergencyStop();
    }
    return false;
  };

  if (!action_policy.allFinite() || !target_policy.allFinite()) {
    return reject("non-finite action or target");
  }

  Vec12f clamped_target_policy = target_policy;
  for (int i = 0; i < rapid_rl::kActionDim; ++i) {
    const float lower = jointLowerLimit(i);
    const float upper = jointUpperLimit(i);
    if (target_policy[i] < lower || target_policy[i] > upper) {
      clamped_target_policy[i] =
          std::max(lower, std::min(upper, target_policy[i]));
      std::cout << "[LeggedGymRL] WARNING: target outside joint limits at policy index "
                << i << ": target=" << target_policy[i]
                << " rad, limits=[" << lower << ", " << upper
                << "] rad, clamped=" << clamped_target_policy[i]
                << " rad; should be disable" << std::endl;
    }
  }

  const Vec12f target_robot =
      rapid_rl::PolicyToRobotOrder(clamped_target_policy);
  const Vec12f current_robot = readRobotQ();
  for (int i = 0; i < rapid_rl::kActionDim; ++i) {
    const float error = std::fabs(target_robot[i] - current_robot[i]);
    const bool exceeded = error > kMaxTargetCurrentError;
    if (exceeded) {
      ++_targetErrorCounts[i];
      _targetErrorPeaks[i] = std::max(_targetErrorPeaks[i], error);
    }
    if (_targetErrorCounts[i] > 0 &&
        (!exceeded || _targetErrorCounts[i] % kTargetErrorReportFrames == 0)) {
      std::cout << "[LeggedGymRL] WARNING: target too far from current joint "
                << i << ": status=" << (exceeded ? "ongoing" : "recovered")
                << ", consecutive_frames=" << _targetErrorCounts[i]
                << ", peak_error=" << _targetErrorPeaks[i]
                << " rad, target=" << target_robot[i]
                << " rad, current=" << current_robot[i]
                << " rad, abs_error=" << error
                << " rad, limit=" << kMaxTargetCurrentError
                << " rad; should be disable (warning only)" << std::endl;
    }
    if (!exceeded) {
      _targetErrorCounts[i] = 0;
      _targetErrorPeaks[i] = 0.0f;
    }
  }

  for (int i = 0; i < rapid_rl::kActionDim; ++i) {
    const float delta = target_robot[i] - _lastTargetQRobot[i];
    const float limited_delta =
        std::max(-kMaxTargetDeltaPerPolicyStep,
                 std::min(kMaxTargetDeltaPerPolicyStep, delta));
    _lastTargetQRobot[i] += limited_delta;
  }

  _lastActionPolicy = action_policy;
  return true;
}

template <typename T>
typename FSM_State_RLJointPD<T>::Vec12f FSM_State_RLJointPD<T>::readRobotQ()
    const {
  Vec12f q;
  for (int leg = 0; leg < 4; ++leg) {
    for (int joint = 0; joint < 3; ++joint) {
      q[leg * 3 + joint] =
          this->_data->_legController->datas[leg].q[joint];
    }
  }
  return q;
}

template <typename T>
typename FSM_State_RLJointPD<T>::Vec12f FSM_State_RLJointPD<T>::readRobotQd()
    const {
  Vec12f qd;
  for (int leg = 0; leg < 4; ++leg) {
    for (int joint = 0; joint < 3; ++joint) {
      qd[leg * 3 + joint] =
          this->_data->_legController->datas[leg].qd[joint];
    }
  }
  return qd;
}

template <typename T>
typename FSM_State_RLJointPD<T>::Vec3f
FSM_State_RLJointPD<T>::readBaseAngularVelocity() const {
  return this->_data->_stateEstimator->getResult().omegaBody;
}

template <typename T>
typename FSM_State_RLJointPD<T>::Vec3f
FSM_State_RLJointPD<T>::readVelocityCommand() const {
  Vec3f command;

  if (this->_data->controlParameters->use_rc) {
    command[0] = static_cast<float>(
        this->_data->_desiredStateCommand->rcCommand->v_des[0]);
    command[1] = static_cast<float>(
        this->_data->_desiredStateCommand->rcCommand->v_des[1]);
    command[2] = static_cast<float>(
        this->_data->_desiredStateCommand->rcCommand->omega_des[2]);
  } else {
    command[0] =
        rapid_rl::kMaxCommandLinearX *
        this->_data->_desiredStateCommand->gamepadCommand->leftStickAnalog[1];
    command[1] =
        -rapid_rl::kMaxCommandLinearY *
        this->_data->_desiredStateCommand->gamepadCommand->leftStickAnalog[0];
    command[2] =
        -rapid_rl::kMaxCommandYaw *
        this->_data->_desiredStateCommand->gamepadCommand->rightStickAnalog[0];
  }

  command[0] = std::max(-rapid_rl::kMaxCommandLinearX,
                        std::min(rapid_rl::kMaxCommandLinearX, command[0]));
  command[1] = std::max(-rapid_rl::kMaxCommandLinearY,
                        std::min(rapid_rl::kMaxCommandLinearY, command[1]));
  command[2] = std::max(-rapid_rl::kMaxCommandYaw,
                        std::min(rapid_rl::kMaxCommandYaw, command[2]));

  if (command.norm() < 0.05f) {
    command.setZero();
  }
  return command;
}

template <typename T>
typename FSM_State_RLJointPD<T>::Vec3f
FSM_State_RLJointPD<T>::readProjectedGravity() const {
  return this->_data->_stateEstimator->getResult().rBody *
         Vec3f(0.0f, 0.0f, -1.0f);
}

template <typename T>
bool FSM_State_RLJointPD<T>::isOrientationUnsafe() const {
  const auto& rpy = this->_data->_stateEstimator->getResult().rpy;
  return std::fabs(rpy[0]) > kMaxRollPitchRad ||
         std::fabs(rpy[1]) > kMaxRollPitchRad;
}

template class FSM_State_RLJointPD<float>;

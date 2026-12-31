#ifndef RAPID_RL_POLICY_RUNNER_H
#define RAPID_RL_POLICY_RUNNER_H

#include <cstdint>
#include <string>
#include <vector>

#include <memory>
#include <onnxruntime_cxx_api.h>

#include "RapidRLPolicyConfig.h"

class rl_onnx_trace_lcmt;

namespace rapid_rl {

struct InferenceTimingSummary {
  uint64_t count = 0;
  float min_ms = 0.0f;
  float mean_ms = 0.0f;
  float p95_ms = 0.0f;
  float max_ms = 0.0f;
};

class OnnxPolicyRunner {
 public:
  using Vec3f = Eigen::Matrix<float, 3, 1>;
  using Vec12f = Eigen::Matrix<float, kActionDim, 1>;

  bool load();
  void resetObservationHistory();
  // Observation updates continue at 20 ms even while the flat policy owns PD.
  bool observe(const Vec3f& base_angular_velocity, const Vec3f& projected_gravity,
               const Vec3f& command, const Vec12f& q_policy,
               const Vec12f& qd_policy, const Vec12f& last_action,
               std::string* error);
  bool inferFromHistory(Vec12f* action, Vec12f* target_q,
                        float* inference_time_ms, std::string* error,
                        rl_onnx_trace_lcmt* trace = nullptr);
  bool historyReady() const { return history_frames_ == kHistorySteps; }
  const Eigen::Matrix<float, kObsDim, 1>& observationHistory() const {
    return observation_history_;
  }
  bool infer(const Vec3f& base_angular_velocity,
             const Vec3f& projected_gravity,
             const Vec3f& command,
             const Vec12f& q_policy,
             const Vec12f& qd_policy,
             const Vec12f& last_action,
             Vec12f* action,
             Vec12f* target_q,
             float* inference_time_ms,
             std::string* error);

  bool ready() const { return ready_; }
  const std::string& error() const { return error_; }
  const std::string& checkpointDir() const { return checkpoint_dir_; }
  const std::string& policyPath() const { return policy_path_; }
  const std::string& inputShape() const { return input_shape_; }
  const std::string& actionShape() const { return action_shape_; }
  bool timingSummary(InferenceTimingSummary* summary) const;

 private:
  void resetTiming();
  void recordTiming(float inference_time_ms);

  bool ready_ = false;
  std::string error_;
  std::string checkpoint_dir_;
  std::string policy_path_;
  std::string input_shape_ = "[]";
  std::string action_shape_ = "[]";
  uint64_t timing_count_ = 0;
  double timing_sum_ms_ = 0.0;
  float timing_min_ms_ = 0.0f;
  float timing_max_ms_ = 0.0f;
  std::vector<float> timing_samples_;
  Eigen::Matrix<float, kObsDim, 1> observation_history_ =
      Eigen::Matrix<float, kObsDim, 1>::Zero();
  int history_frames_ = 0;

  bool runPolicy(Vec12f* action, std::string* error,
                 rl_onnx_trace_lcmt* trace = nullptr);
  std::unique_ptr<Ort::Env> env_;
  std::unique_ptr<Ort::Session> session_;
  Ort::Value policy_input_tensor_{nullptr};
  std::string input_name_;
  std::string output_name_;

};

}  // namespace rapid_rl

#endif  // RAPID_RL_POLICY_RUNNER_H

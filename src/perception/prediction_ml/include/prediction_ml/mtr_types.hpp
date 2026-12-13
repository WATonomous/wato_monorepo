// Copyright (c) 2025-present WATonomous. All rights reserved.
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#ifndef PREDICTION_ML__MTR_TYPES_HPP_
#define PREDICTION_ML__MTR_TYPES_HPP_

#include <cstdint>
#include <string>
#include <vector>

#include "geometry_msgs/msg/pose_stamped.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "lanelet_msgs/msg/lanelet_ahead.hpp"
#include "vision_msgs/msg/detection3_d_array.hpp"
#include "world_model_msgs/msg/prediction.hpp"

namespace prediction_ml
{

// MTR execution mode. Disabled yields fallback-only output.
enum class MtrMode
{
  Disabled,
  TensorRt
};

struct MtrConfig
{
  MtrMode mode{MtrMode::Disabled};
  // TensorRT only: when engine_path does not exist, build it from this ONNX model first.
  std::string onnx_path;
  std::string engine_path;
  // Optional map-capable engine, built and loaded the same way; empty map_engine_path disables it.
  // Frames with fresh lanes run on it, all others on engine_path. Both share metadata_path.
  std::string map_onnx_path;
  std::string map_engine_path;
  std::string metadata_path;
  double cache_ttl_s{0.5};
  int selected_target_agent_limit{8};
  // Only agents whose history shows motion become MTR targets; stationary ones keep the fallback's
  // zero-length path instead of an occasional phantom path from the model.
  bool moving_targets_only{false};
  // Half-angle from ego heading that counts as "forward" for target priority (degrees).
  // 90 => front hemisphere, including agents beside the car at ±90°.
  double target_forward_half_angle_deg{90.0};
  // Evaluation only: when non-empty, select these detection ids as MTR targets in this
  // order, bypassing the forward-hemisphere/distance heuristic. The quality harness sets
  // this to Waymo's tracks_to_predict. Empty is the production default.
  std::vector<std::string> pinned_target_ids;
  // Native interval between consecutive future trajectory samples emitted by MTR.
  double model_time_step_s{0.1};
  int history_steps{11};
  double history_rate_hz{10.0};
  // Estimate each track's velocity from its own positions over the history window instead of the
  // tracker's linear_velocity, which is relative to the moving ego when tracking runs in the sensor
  // frame (lidar_cc) without ego-motion compensation.
  bool velocity_from_history{false};
  // Zero every height and box-size input (agent z and box dims, map z and dir_z). Set for a model
  // trained on data that has neither, e.g. Argoverse 2; leave off only for the Waymo parity
  // checkpoint (offline tests, never the car).
  bool planar_inputs{false};
  // Static ego (SDC) bounding-box dimensions (metres). Used to give the ego row a real
  // footprint in obj_trajs instead of a zero-size box, matching MTR training. Defaults are
  // the Kia Soul EV chassis from eve_description (eve_chassis.xacro).
  double ego_length{4.0936};
  double ego_width{1.3579};
  double ego_height{1.4090};
};

// One engine binding (name + dtype + shape) used for contract validation.
struct MtrTensorSpec
{
  std::string name;
  std::string dtype;
  std::vector<int64_t> shape;
};

struct MtrModelContract
{
  std::vector<MtrTensorSpec> inputs;
  std::vector<MtrTensorSpec> outputs;
};

// Per-tick bundle handed to the scene builder.
struct MtrFrameContext
{
  vision_msgs::msg::Detection3DArray detections;
  geometry_msgs::msg::PoseStamped ego_pose;
  // Body-frame twist from the validated Odometry.child_frame_id. SceneBuilder rotates linear
  // velocity into the map frame using ego_pose before packing target-relative features.
  geometry_msgs::msg::Twist ego_velocity;
  lanelet_msgs::msg::LaneletAhead lanelet_ahead;
  double timestamp{0.0};
  bool has_ego{false};
  bool has_ego_velocity{false};
  bool has_map{false};
};

// Maps a target slot back to its source detection and map-frame pose.
struct MtrTargetSidecar
{
  std::string detection_id;
  int track_index{0};
  double center_x{0.0};
  double center_y{0.0};
  double center_z{0.0};  // MTR predicts x/y only; predicted poses keep the agent's current height
  double center_heading{0.0};
};

struct MtrBatchSidecar
{
  std::vector<MtrTargetSidecar> targets;
  std::string frame_id;
};

// Flat MTR input buffers (row-major) plus shapes and the sidecar.
struct MtrInputTensors
{
  std::vector<float> obj_trajs;
  std::vector<uint8_t> obj_trajs_mask;
  std::vector<float> obj_trajs_last_pos;
  std::vector<int64_t> track_index_to_predict;
  std::vector<int64_t> center_type_ids;
  std::vector<float> map_polylines;
  std::vector<uint8_t> map_polylines_mask;
  std::vector<float> map_polylines_center;
  std::vector<int64_t> obj_trajs_shape;
  std::vector<int64_t> map_polylines_shape;
  MtrBatchSidecar sidecar;
  bool valid{false};
};

// Raw MTR outputs: pred_scores [num_target, K], pred_trajs [num_target, K, T, C].
struct MtrOutputTensors
{
  std::vector<float> pred_scores;
  std::vector<float> pred_trajs;
  std::vector<int64_t> scores_shape;
  std::vector<int64_t> trajs_shape;
  bool valid{false};
};

// Converted per-object result (map frame, world_model_msgs/Prediction).
struct MtrObjectPrediction
{
  std::string detection_id;
  std::vector<world_model_msgs::msg::Prediction> predictions;
};

struct MtrInferenceResult
{
  std::vector<MtrObjectPrediction> objects;
  bool ok{false};
  std::string error;
};

// Parse "disabled" | "tensorrt" (case-insensitive) into MtrMode; throws
// std::invalid_argument for anything else.
MtrMode parseMtrMode(const std::string & mode_str);

// Load expected/actual engine contract from a JSON/YAML metadata file.
MtrModelContract loadMtrModelContract(const std::string & metadata_path);

// Returns true if actual matches expected; fills error otherwise.
bool validateMtrModelContract(const MtrModelContract & expected, const MtrModelContract & actual, std::string & error);

}  // namespace prediction_ml

#endif  // PREDICTION_ML__MTR_TYPES_HPP_

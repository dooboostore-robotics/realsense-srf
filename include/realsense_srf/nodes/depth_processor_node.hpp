#pragma once

#include <condition_variable>
#include <functional>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <thread>
#include <vector>

#include "realsense_srf/depth_processing.hpp"
#include "srf_engine/msgs.hpp"
#include "srf_engine/node.hpp"
#include "srf_tf/buffer.hpp"
#include "srf_tf/tf_topics.hpp"

namespace realsense_srf {

// Runs process_depth() on the camera's live images: subscribes to the raw depth and color topics, looks up both camera
// poses in TF at the frame's time, and publishes
//   <output_topic>         Image 16UC1 (mm) aligned to the color image, frame_id = <output_frame>
//   <output_topic>/pose    String JSON per frame: {"stamp", "frame", "steps": {step: on}, "floor_fit", "fitted",
//                          "angle_deg", "dz_cm", "fill", "filled", "base_from_camera": {"t": [x,y,z], "q": [x,y,z,w]}}
//   TF <base_frame> → <output_frame>  the corrected color camera pose (equal to <color_frame> when the floor fit is off)
//   diagnostics            one "RealSense depth processing" status (frames processed, last frame age, floor fit)
// Consumers measure 3D from the processed depth and the TF of its frame_id, so every consumer sees one frame the same way.
// Works the same on the real camera, the simulator's stand-in and a played-back bag (it only reads topics).
//
// Parameters (defaults) — every step can be switched at runtime through the parameter services; the topics and frames
// (color_topic … depth_frame) are read-only:
//   color_topic "camera/color/image_raw", depth_topic "camera/depth/image_rect_raw",
//   output_topic "camera/depth/image_rect_raw/process", output_frame "camera_color_optical_frame_fitted",
//   base_frame "base_link", color_frame "camera_color_optical_frame", depth_frame "camera_depth_optical_frame",
//   color_hfov_deg 70.36, depth_hfov_deg 89.90, depth_vfov_deg 58.63 (pinhole with the principal point at the image center;
//     defaults are a D435 at 640x360),
//   mask true (drop the pixels from set_mask_provider), range_filter true + max_range_m 3.0,
//   floor_fit false + floor_z -0.01, body_filter false + body_box [] ([x_min, x_max, |y|] in base_frame),
//   fill_holes true + fill_max_gap_px 4 + fill_max_depth_diff_m 0.03,
//   diagnostics_period 1.0, data_timeout 2.0
class DepthProcessorNode final : public srf_engine::Node {
 public:
  // Pixels the camera sees of the robot itself at time `stamp` (e.g. a gripper whose shape depends on how far it is open).
  // Called on the worker thread for each frame; `tf` is this node's TF buffer.
  using MaskProvider = std::function<std::vector<Polygon>(const srf_tf::Buffer& tf, double stamp)>;

  explicit DepthProcessorNode(srf_engine::Context& context, std::string name = "depth_processor",
                              std::map<std::string, srf_engine::ParamValue> parameters = {});
  ~DepthProcessorNode() override;
  DepthProcessorNode(const DepthProcessorNode&) = delete;
  DepthProcessorNode& operator=(const DepthProcessorNode&) = delete;

  void set_mask_provider(MaskProvider provider);
  [[nodiscard]] std::string output_topic() const { return output_topic_; }
  [[nodiscard]] std::string output_frame() const { return output_frame_; }

 private:
  void loop();
  void publish_diagnostics();

  std::string color_topic_, depth_topic_, output_topic_, output_frame_, base_frame_, color_frame_, depth_frame_;
  srf_engine::Parameter<double> color_hfov_, depth_hfov_, depth_vfov_;
  srf_engine::Parameter<bool> mask_on_, range_on_, floor_fit_on_, body_on_, fill_on_;
  srf_engine::Parameter<double> max_range_m_, floor_z_, fill_diff_m_, data_timeout_;
  srf_engine::Parameter<std::int64_t> fill_gap_;
  srf_engine::Parameter<std::vector<double>> body_box_;
  srf_tf::Buffer tf_buffer_;
  std::unique_ptr<srf_tf::TransformListener> tf_listener_;
  std::unique_ptr<srf_tf::TransformBroadcaster> tf_broadcaster_;
  srf_engine::Subscription<srf_engine::msgs::Image> color_subscription_, depth_subscription_;
  srf_engine::Timer diagnostics_timer_;
  std::mutex mutex_;  // guards everything below
  std::condition_variable cv_;
  std::optional<srf_engine::msgs::Image> color_, depth_;
  MaskProvider mask_provider_;
  std::size_t processed_ = 0;
  double last_stamp_ = -1.0, last_wall_ = -1.0;
  bool last_fitted_ = false;
  double last_angle_deg_ = 0.0, last_dz_m_ = 0.0;
  bool closing_ = false;
  std::thread worker_;
};

}  // namespace realsense_srf

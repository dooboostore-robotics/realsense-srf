#pragma once

#include <condition_variable>
#include <deque>
#include <functional>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <thread>
#include <vector>

#include "realsense_srf/depth_processing.hpp"
#include "srf_engine/lifecycle/lifecycle_node.hpp"
#include "srf_engine/msgs.hpp"
#include "srf_tf/buffer.hpp"
#include "srf_tf/tf_topics.hpp"

namespace realsense_srf {

class RealSenseBaseHardware;
class RealSenseSensor;

// The one thing to create: starts the camera, publishes its images and registers itself with context.devices().
// Hand it the real RealSenseHardware (owned) or any RealSenseBaseHardware, e.g. a simulator stand-in (borrowed).
//
// Colored point cloud (like ROS realsense2_camera pointcloud.enable): with pointcloud true, every depth frame also becomes
// a PointCloud2 on <pointcloud_topic> in <depth_frame> — x y z rgb, points outside the color image dropped
// (see point_cloud.hpp), from the depth and color frames captured together (same stamp, like a librealsense frameset;
// a depth frame with no color within 20 ms is skipped). Off by default; switch it at runtime through the parameter services. Needs TF
// <color_frame> ← <depth_frame> (the robot's URDF) and the lens fields of view below. set_mask_provider() tells it
// where the color image shows the robot itself (a gripper too close for depth), so points hidden behind it are dropped.
//
// States (LifecycleNode, srf-engine docs/lifecycle.md): configure opens the camera and looks for it, active publishes, cleanup closes it.
// It starts by itself. While the camera is away the node is inactive, and active again when it is back — unless a person deactivated it.
//
// Parameters (defaults; the topics except pointcloud_topic and the frames are read-only, the rest can be changed at runtime
// through the parameter services):
//   camera_name "camera" (like ROS realsense2_camera: the prefix of the topic and frame defaults below, so two cameras on one
//     robot are "front" → front/color/image_raw, front_color_optical_frame …; a topic or frame given explicitly wins),
//   color_topic "<camera_name>/color/image_raw", depth_topic "<camera_name>/depth/image_rect_raw",
//   color_frame "<camera_name>_color_optical_frame", depth_frame "<camera_name>_depth_optical_frame",
//   diagnostics_topic "diagnostics", period 1/30 s (how often new frames are picked up),
//   depth_period 0.2 s (depth publish interval),
//   enable_color true, enable_depth true (like ROS realsense2_camera; off = that stream is not published — switch at runtime),
//   enable_color_info true, enable_depth_info true: camera_info next to each image (lens of that image: factory calibration, or the fields of view below),
//   pointcloud false, pointcloud_topic "<camera_name>/depth/color/points", pointcloud_period 0 s (at least this long between clouds; 0 = every depth frame),
//   mask_shadow 0 (fraction of the color width also hidden left of the robot mask — the stereo shadow, see make_point_cloud),
//   color_hfov_deg 70.36, depth_hfov_deg 89.90, depth_vfov_deg 58.63 (pinhole with the principal point at the image
//     center; defaults are a D435 at 640x360, the same as DepthProcessorNode)
class RealSenseNode final : public srf_engine::LifecycleNode {
 public:
  RealSenseNode(srf_engine::Context& context, std::unique_ptr<RealSenseBaseHardware> camera, std::string name = "realsense",
                std::map<std::string, srf_engine::ParamValue> parameters = {});
  RealSenseNode(srf_engine::Context& context, RealSenseBaseHardware& camera, std::string name = "realsense",
                std::map<std::string, srf_engine::ParamValue> parameters = {});
  ~RealSenseNode() override;
  RealSenseNode(const RealSenseNode&) = delete;
  RealSenseNode& operator=(const RealSenseNode&) = delete;

  [[nodiscard]] RealSenseBaseHardware& camera() { return camera_; }

  // Pixels the color camera sees of the robot itself at time `stamp`, in color-image coordinates (0..1000) — the same
  // shape as DepthProcessorNode::MaskProvider, which takes depth-image coordinates. Called on the point cloud thread
  // for each frame; `tf` is this node's TF buffer.
  using MaskProvider = std::function<std::vector<Polygon>(const srf_tf::Buffer& tf, double stamp)>;
  void set_mask_provider(MaskProvider provider);

 private:
  CallbackReturn on_configure(const State& previous) override;
  CallbackReturn on_activate(const State& previous) override;
  CallbackReturn on_cleanup(const State& previous) override;
  [[nodiscard]] bool streaming() const;       // frames come; a camera that is open but silent is not there yet
  [[nodiscard]] std::string trouble() const;  // why there are no frames
  void point_cloud_loop();

  std::unique_ptr<RealSenseBaseHardware> owned_;
  RealSenseBaseHardware& camera_;
  std::unique_ptr<RealSenseSensor> sensor_;
  srf_engine::Parameter<double> period_;

  std::string color_frame_, depth_frame_;
  srf_engine::Parameter<bool> pointcloud_on_, color_on_, depth_on_, allow_no_texture_points_;
  srf_engine::Parameter<std::string> pointcloud_topic_;
  srf_engine::Parameter<double> pointcloud_period_;
  srf_engine::Parameter<double> mask_shadow_;
  srf_engine::Parameter<double> color_hfov_, depth_hfov_, depth_vfov_;
  srf_tf::Buffer tf_buffer_;
  std::unique_ptr<srf_tf::TransformListener> tf_listener_;
  std::mutex mutex_;  // guards the frames below and closing_
  std::condition_variable cv_;
  std::deque<srf_engine::msgs::Image> colors_;  // the last few, to find the one captured with each depth frame
  std::optional<srf_engine::msgs::Image> depth_;
  bool fresh_ = false;  // a frame arrived since the last pairing attempt
  MaskProvider mask_provider_;
  bool closing_ = false;
  std::thread worker_;
  // Last, so they go first: no callback can reach the mutex or the frames while they are being destroyed.
  srf_engine::Subscription<srf_engine::msgs::Image> color_subscription_, depth_subscription_;
};

}  // namespace realsense_srf

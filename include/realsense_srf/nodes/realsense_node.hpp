#pragma once

#include <map>
#include <memory>
#include <string>

#include "srf_engine/node.hpp"

namespace realsense_srf {

class RealSenseCamera;
class RealSenseSensor;

// The one thing to create: starts the camera, publishes its images and registers itself with context.sensors().
// Hand it the real RealSenseDevice (owned) or any RealSenseCamera, e.g. a simulator stand-in (borrowed).
//
// Parameters (defaults):
//   color_topic "camera/color/image_raw", depth_topic "camera/depth/image_rect_raw",
//   color_frame "camera_color_optical_frame", depth_frame "camera_depth_optical_frame",
//   diagnostics_topic "diagnostics", period 1/30 s (how often new frames are picked up),
//   depth_period 0.2 s (depth publish interval)
class RealSenseNode final : public srf_engine::Node {
 public:
  RealSenseNode(srf_engine::Context& context, std::unique_ptr<RealSenseCamera> camera, std::string name = "realsense",
                std::map<std::string, srf_engine::ParamValue> parameters = {});
  RealSenseNode(srf_engine::Context& context, RealSenseCamera& camera, std::string name = "realsense",
                std::map<std::string, srf_engine::ParamValue> parameters = {});
  ~RealSenseNode() override;

  [[nodiscard]] RealSenseCamera& camera() { return camera_; }

 private:
  std::unique_ptr<RealSenseCamera> owned_;
  RealSenseCamera& camera_;
  std::unique_ptr<RealSenseSensor> sensor_;
};

}  // namespace realsense_srf

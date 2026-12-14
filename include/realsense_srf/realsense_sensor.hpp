#pragma once

#include <cstdint>
#include <string>

#include "srf_engine/context.hpp"
#include "srf_engine/sensor/sensor.hpp"

namespace realsense_srf {

class RealSenseCamera;

// Sensor logic layer for RealSense.
// Takes the latest color/depth frames from the physical device, publishes them as Image topics,
// and reports the camera status to diagnostics every second.
class RealSenseSensor final : public srf_engine::sensor::Sensor {
 public:
  RealSenseSensor(srf_engine::Context& context, RealSenseCamera& device,
                  std::string color_topic = "camera/color/image_raw",
                  std::string depth_topic = "camera/depth/image_rect_raw",
                  std::string color_frame = "camera_color_optical_frame",
                  std::string depth_frame = "camera_depth_optical_frame",
                  std::string diagnostics_topic = "diagnostics",
                  double depth_period = 0.2);

  [[nodiscard]] bool is_connected() const override;
  bool read(double time, double period) override;

  [[nodiscard]] std::uint64_t color_published() const { return color_published_; }
  [[nodiscard]] std::uint64_t depth_published() const { return depth_published_; }

 private:
  void publish_diagnostics(double time);
  void update_rates(double time);

  RealSenseCamera& device_;
  std::string color_topic_;
  std::string depth_topic_;
  std::string color_frame_;
  std::string depth_frame_;
  std::string diagnostics_topic_;
  double depth_period_;
  double last_depth_ = -1.0;
  double last_diagnostics_ = -1.0;
  double last_rate_time_ = -1.0;
  std::uint64_t color_published_ = 0;
  std::uint64_t depth_published_ = 0;
  std::uint64_t rate_color_ = 0;
  std::uint64_t rate_depth_ = 0;
  double color_rate_ = 0.0;
  double depth_rate_ = 0.0;
};

}  // namespace realsense_srf

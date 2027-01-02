#pragma once

#include <cstdint>
#include <optional>
#include <string>

#include "srf_engine/context.hpp"
#include "srf_engine/device/sensor.hpp"

namespace realsense_srf {

class RealSenseBaseHardware;

// Sensor logic layer for RealSense.
// Takes the latest color/depth frames from the physical device, publishes them as Image topics,
// and reports the camera status to diagnostics every second.
class RealSenseSensor final : public srf_engine::device::Sensor {
 public:
  RealSenseSensor(srf_engine::Context& context, RealSenseBaseHardware& device,
                  std::string color_topic = "camera/color/image_raw",
                  std::string depth_topic = "camera/depth/image_rect_raw",
                  std::string color_frame = "camera_color_optical_frame",
                  std::string depth_frame = "camera_depth_optical_frame",
                  std::string diagnostics_topic = "diagnostics",
                  double depth_period = 0.2,
                  std::string node = "");  // the node it publishes for: nothing is taken or published while that node is not active

  [[nodiscard]] bool is_connected() const override;
  bool read(double time, double period) override;

  // Runtime switches (RealSenseNode parameters enable_color · enable_depth · pointcloud): a stream that is off is neither
  // taken nor published. All three are reported in diagnostics (color_enabled · depth_enabled · pointcloud) for the viewers.
  void set_switches(srf_engine::Parameter<bool> color, srf_engine::Parameter<bool> depth, srf_engine::Parameter<bool> pointcloud);
  // Runtime depth publish interval (RealSenseNode parameter depth_period); without it the constructor's depth_period is used.
  void set_depth_period(srf_engine::Parameter<double> depth_period);

  [[nodiscard]] std::uint64_t color_published() const { return color_published_; }
  [[nodiscard]] std::uint64_t depth_published() const { return depth_published_; }

 private:
  void publish_diagnostics(double time);
  void update_rates(double time);

  RealSenseBaseHardware& device_;
  std::optional<srf_engine::Parameter<bool>> color_on_, depth_on_, pointcloud_on_;
  std::optional<srf_engine::Parameter<double>> depth_period_param_;
  std::string color_topic_;
  std::string depth_topic_;
  std::string color_frame_;
  std::string depth_frame_;
  std::string diagnostics_topic_;
  std::string node_;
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

#include "realsense_srf/devices/sensor/realsense_sensor.hpp"

#include <cstdio>
#include <cstring>
#include <utility>
#include <vector>

#include "realsense_srf/hardware/realsense_base_hardware.hpp"
#include "srf_engine/msgs.hpp"
#include "srf_engine/qos.hpp"

namespace realsense_srf {

namespace {

std::string fixed(double value, int digits) {
  char text[32];
  std::snprintf(text, sizeof(text), "%.*f", digits, value);
  return text;
}

}  // namespace

RealSenseSensor::RealSenseSensor(srf_engine::Context& context, RealSenseBaseHardware& device,
                                 std::string color_topic, std::string depth_topic,
                                 std::string color_frame, std::string depth_frame,
                                 std::string diagnostics_topic, double depth_period, std::string node)
    : srf_engine::device::Sensor(context), device_(device), color_topic_(std::move(color_topic)),
      depth_topic_(std::move(depth_topic)), color_frame_(std::move(color_frame)),
      depth_frame_(std::move(depth_frame)), diagnostics_topic_(std::move(diagnostics_topic)), node_(std::move(node)),
      depth_period_(depth_period > 0.0 ? depth_period : 0.2) {}

bool RealSenseSensor::is_connected() const { return device_.is_connected(); }

void RealSenseSensor::set_switches(srf_engine::Parameter<bool> color, srf_engine::Parameter<bool> depth,
                                   srf_engine::Parameter<bool> pointcloud) {
  color_on_ = std::move(color);
  depth_on_ = std::move(depth);
  pointcloud_on_ = std::move(pointcloud);
}

void RealSenseSensor::set_depth_period(srf_engine::Parameter<double> depth_period) {
  depth_period_param_ = std::move(depth_period);
}

bool RealSenseSensor::read(double time, double period) {
  (void)period;
  const double stamp = now();

  const bool active = context().topics().node_active(node_);
  const bool color_on = active && (!color_on_ || color_on_->value()), depth_on = active && (!depth_on_ || depth_on_->value());
  if (auto frame = color_on ? device_.take_color() : std::nullopt) {
    srf_engine::msgs::Image message;
    message.header = srf_engine::msgs::Header{frame->stamp > 0.0 ? frame->stamp : stamp, color_frame_};  // capture time
    message.width = frame->width;
    message.height = frame->height;
    message.encoding = std::move(frame->encoding);
    message.step = frame->step;
    message.data = std::move(frame->data);
    if (!color_topic_.empty()) {
      context().topics().publish<srf_engine::msgs::Image>(color_topic_, std::move(message),
                                                     srf_engine::QOS_SENSOR_DATA, node_);
    }
    ++color_published_;
  }

  // Polling is faster than the stream (takes only new frames). A threshold equal to the period lets poll jitter skip frames (15 Hz became 9 Hz) → 3/4 period
  const double depth_period = depth_period_param_ ? depth_period_param_->value() : depth_period_;
  if (depth_on && time - last_depth_ >= 0.75 * depth_period) {
    if (auto frame = device_.take_depth()) {
      srf_engine::msgs::Image message;
      message.header = srf_engine::msgs::Header{frame->stamp > 0.0 ? frame->stamp : stamp, depth_frame_};  // capture time
      message.width = frame->width;
      message.height = frame->height;
      message.encoding = std::move(frame->encoding);
      message.step = frame->step;
      message.data = std::move(frame->data);
      if (!depth_topic_.empty()) {
        context().topics().publish<srf_engine::msgs::Image>(depth_topic_, std::move(message),
                                                       srf_engine::QOS_SENSOR_DATA, node_);
      }
      ++depth_published_;
      last_depth_ = time;  // based on the taken frame — polls without a frame don't push the threshold back
    }
  }

  update_rates(time);
  if (time - last_diagnostics_ >= 1.0) {
    publish_diagnostics(time);
    last_diagnostics_ = time;
  }
  return device_.is_connected();
}

void RealSenseSensor::update_rates(double time) {
  if (last_rate_time_ < 0.0) {
    last_rate_time_ = time;
    rate_color_ = color_published_;
    rate_depth_ = depth_published_;
    return;
  }
  const double elapsed = time - last_rate_time_;
  if (elapsed < 1.0) {
    return;
  }
  color_rate_ = static_cast<double>(color_published_ - rate_color_) / elapsed;
  depth_rate_ = static_cast<double>(depth_published_ - rate_depth_) / elapsed;
  rate_color_ = color_published_;
  rate_depth_ = depth_published_;
  last_rate_time_ = time;
}

void RealSenseSensor::publish_diagnostics(double time) {
  const RealSenseStats stats = device_.stats();
  if (stats.state == RealSenseState::Unknown && stats.serial.empty() && !stats.running) {
    return;  // No diagnostics when the configuration has no camera at all.
  }
  srf_engine::msgs::DiagnosticStatus status;
  status.name = "RealSense D435";
  status.hardware_id = stats.serial;
  const bool fresh = stats.color_age <= 2.0 || stats.depth_age <= 2.0;
  const std::string looking = " - looking for it (" + fixed(stats.waiting, 0) + " s)" + (stats.trouble.empty() ? "" : ": " + stats.trouble);
  if (stats.state == RealSenseState::Stopped) {
    status.level = 0;
    status.message = "stopped on purpose";
  } else if (stats.state == RealSenseState::Lost) {
    status.level = 2;
    status.message = "disconnected" + looking;
  } else if (stats.state == RealSenseState::Starting) {
    status.level = 1;
    status.message = "starting" + (stats.trouble.empty() ? "" : looking);
  } else if (!stats.running) {
    status.level = 2;
    status.message = "disconnected";
  } else if (!fresh) {
    status.level = 1;
    status.message = "no frames";
  } else {
    status.level = 0;
    status.message = "streaming";
    if (stats.reconnects > 0) status.message += " (reconnected: " + std::to_string(stats.reconnects) + ")";
  }
  if (status.level == 0 && stats.running && stats.usb.starts_with("2")) status.message += " - USB 2: depth may not arrive, use a USB 3 port and cable";
  constexpr const char* kStates[] = {"-", "starting", "streaming", "lost", "stopped"};  // RealSenseState
  status.values = {
      {"state", kStates[static_cast<int>(stats.state)]},
      {"waiting", fixed(stats.waiting, 1)},
      {"reconnects", std::to_string(stats.reconnects)},
      {"usb", stats.usb.empty() ? "-" : stats.usb},
      {"serial", stats.serial.empty() ? "-" : stats.serial},
      {"firmware", stats.firmware.empty() ? "-" : stats.firmware},
      {"frames", std::to_string(stats.frames)},
      {"color_frames", std::to_string(stats.color_frames)},
      {"depth_frames", std::to_string(stats.depth_frames)},
      {"color_fps", fixed(color_rate_, 1)},
      {"depth_fps", fixed(depth_rate_, 1)},
      {"color_age", fixed(stats.color_age, 2)},
      {"depth_age", fixed(stats.depth_age, 2)},
      {"color_topic", color_topic_},
      {"depth_topic", depth_topic_},
      {"color_enabled", !color_on_ || color_on_->value() ? "on" : "off"},
      {"depth_enabled", !depth_on_ || depth_on_->value() ? "on" : "off"},
      {"pointcloud", pointcloud_on_ && pointcloud_on_->value() ? "on" : "off"},
  };
  srf_engine::msgs::DiagnosticArray array;
  array.header = srf_engine::msgs::Header{now(), color_frame_};
  array.status.push_back(std::move(status));
  if (!diagnostics_topic_.empty()) {
    context().topics().publish<srf_engine::msgs::DiagnosticArray>(
        diagnostics_topic_, std::move(array), srf_engine::QOS_DEFAULT);
  }
  (void)time;
}

}  // namespace realsense_srf

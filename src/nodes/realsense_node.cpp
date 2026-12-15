#include "realsense_srf/nodes/realsense_node.hpp"

#include <utility>

#include "realsense_srf/realsense_camera.hpp"
#include "realsense_srf/realsense_sensor.hpp"
#include "srf_engine/sensor/sensor_manager.hpp"

namespace realsense_srf {

namespace {
bool positive(double value) { return value > 0.0; }
}  // namespace

RealSenseNode::RealSenseNode(srf_engine::Context& context, std::unique_ptr<RealSenseCamera> camera, std::string name,
                             std::map<std::string, srf_engine::ParamValue> parameters)
    : RealSenseNode(context, *camera, std::move(name), std::move(parameters)) {
  owned_ = std::move(camera);
}

RealSenseNode::RealSenseNode(srf_engine::Context& context, RealSenseCamera& camera, std::string name,
                             std::map<std::string, srf_engine::ParamValue> parameters)
    : Node(context, std::move(name), std::move(parameters)), camera_(camera) {
  const std::string color_topic = declare_parameter<std::string>("color_topic", "camera/color/image_raw");
  const std::string depth_topic = declare_parameter<std::string>("depth_topic", "camera/depth/image_rect_raw");
  const std::string color_frame = declare_parameter<std::string>("color_frame", "camera_color_optical_frame");
  const std::string depth_frame = declare_parameter<std::string>("depth_frame", "camera_depth_optical_frame");
  const std::string diagnostics_topic = declare_parameter<std::string>("diagnostics_topic", "diagnostics");
  const double period = declare_parameter<double>("period", 1.0 / 30.0, positive);
  const double depth_period = declare_parameter<double>("depth_period", 0.2, positive);
  camera_.start();
  sensor_ = std::make_unique<RealSenseSensor>(context, camera_, color_topic, depth_topic, color_frame, depth_frame,
                                              diagnostics_topic, depth_period);
  if (!context.sensors().add(*sensor_, this->name(), period)) {
    logger().warn("RealSenseNode: could not register sensor '%s' (name taken?)", this->name().c_str());
  }
}

RealSenseNode::~RealSenseNode() {
  context().sensors().remove(name());
  camera_.stop();
}

}  // namespace realsense_srf

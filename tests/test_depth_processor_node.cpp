// DepthProcessorNode: raw depth + color + TF in → processed depth, its pose JSON and the corrected camera TF out
#include <atomic>
#include <chrono>
#include <cmath>
#include <memory>
#include <string>
#include <thread>

#include "realsense_srf/nodes/depth_processor_node.hpp"
#include "srf_tf/tf_topics.hpp"
#include "srf_engine/util/json.hpp"
#include "test_framework.hpp"

SRF_TEST(depth_processor_node_publishes_processed_depth) {
  srf_engine::Context context;
  std::atomic<int> images{0};
  std::atomic<double> filled{-1.0};
  std::atomic<bool> masked{false};
  auto image_sub = context.topics().subscribe<srf_engine::msgs::Image>("camera/depth/image_rect_raw/process", [&](const srf_engine::msgs::Image& m) {
    if (m.encoding == "16UC1" && m.width == 64 && m.height == 48 && m.header.frame_id == "camera_color_optical_frame_fitted") ++images;
  });
  auto pose_sub = context.topics().subscribe<srf_engine::msgs::String>("camera/depth/image_rect_raw/process/pose", [&](const srf_engine::msgs::String& m) {
    if (const auto j = srf_engine::Json::parse(m.data)) {
      filled = (*j)["filled"].as_double(-1.0);
      masked = (*j)["steps"]["mask"].as_bool(false);
    }
  });
  realsense_srf::DepthProcessorNode node(context, "depth_processor", {{"color_hfov_deg", 60.0}, {"depth_hfov_deg", 60.0}, {"depth_vfov_deg", 47.0}});
  std::atomic<int> mask_calls{0};
  node.set_mask_provider([&](const srf_tf::Buffer&, double) {
    ++mask_calls;
    return std::vector<realsense_srf::Polygon>{{{0, 0}, {100, 0}, {100, 100}, {0, 100}}};
  });
  // Camera 0.5 m above the floor looking down; both lenses at the same place
  srf_engine::Node helper(context, "helper");
  srf_tf::StaticTransformBroadcaster tf(helper);
  for (const char* frame : {"camera_color_optical_frame", "camera_depth_optical_frame"}) {
    srf_engine::msgs::TransformStamped t;
    t.header.frame_id = "base_link";
    t.child_frame_id = frame;
    t.transform.translation = {0.0, 0.0, 0.5};
    t.transform.rotation = {1.0, 0.0, 0.0, 0.0};
    tf.send_transform(t);
  }
  srf_engine::msgs::Image color, depth;
  color.width = depth.width = 64, color.height = depth.height = 48;
  color.encoding = "rgb8";
  depth.encoding = "16UC1";
  depth.step = 128;
  depth.data.assign(128 * 48, 0);
  for (std::size_t i = 0; i < depth.data.size(); i += 2) depth.data[i] = 0xF4, depth.data[i + 1] = 0x01;  // 500 mm
  depth.data[20 * 128 + 40] = depth.data[20 * 128 + 41] = 0;                                              // a one-pixel hole
  for (int i = 0; i < 100 && images.load() < 2; ++i) {
    color.header.stamp = depth.header.stamp = context.now();
    context.topics().publish("camera/color/image_raw", color);
    context.topics().publish("camera/depth/image_rect_raw", depth);
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
  }
  CHECK(images.load() >= 2);
  CHECK(mask_calls.load() >= 1);
  CHECK(masked.load());
  CHECK(filled.load() >= 1.0);  // the hole is filled
  // A step switched off at runtime through the parameters is reflected in the next frames
  context.parameters().set("depth_processor", "fill_holes", srf_engine::ParamValue{false});
  filled = -1.0;
  for (int i = 0; i < 100 && filled.load() != 0.0; ++i) {
    color.header.stamp = depth.header.stamp = context.now();
    context.topics().publish("camera/color/image_raw", color);
    context.topics().publish("camera/depth/image_rect_raw", depth);
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
  }
  CHECK_EQ(0.0, filled.load());
  context.shutdown();
}

SRF_TEST(depth_processor_node_diagnostics_period_live_topics_read_only) {  // ROS 2: the timer follows, topics are read-only
  namespace rcl = srf_engine::msgs::rcl_interfaces;
  srf_engine::Context context;
  realsense_srf::DepthProcessorNode node(context);
  srf_engine::Node client(context, "depth_param_client");
  rcl::SetParametersRequest request;
  rcl::Parameter p;
  p.name = "diagnostics_period";
  p.value.type = static_cast<std::uint8_t>(rcl::ParameterType::Double);
  p.value.double_value = 0.25;
  request.parameters.push_back(p);
  p = {};
  p.name = "output_topic";
  p.value.type = static_cast<std::uint8_t>(rcl::ParameterType::String);
  p.value.string_value = "other";
  request.parameters.push_back(p);
  const auto response = client.call_service<rcl::SetParametersRequest, rcl::SetParametersResponse>("depth_processor/set_parameters", request);
  CHECK_EQ(2U, response.results.size());
  if (response.results.size() == 2) {
    CHECK(response.results[0].successful);
    CHECK(!response.results[1].successful);
  }
  CHECK_EQ(std::string("camera/depth/image_rect_raw/process"), node.output_topic());
  bool found = false;
  for (const auto& timer : context.timers().stats())
    if (std::abs(timer.period - 0.25) < 1e-9) found = true;
  CHECK(found);
}

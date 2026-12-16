// RealSenseNode point cloud: each depth frame is paired with the color frame of its own stamp, not the latest one
#include <atomic>
#include <chrono>
#include <cstring>
#include <optional>
#include <thread>
#include <vector>

#include "realsense_srf/nodes/realsense_node.hpp"
#include "realsense_srf/realsense_camera.hpp"
#include "srf_engine/sensor/sensor_manager.hpp"
#include "srf_engine/time/time.hpp"
#include "test_framework.hpp"

namespace {

class NoCamera final : public realsense_srf::RealSenseCamera {  // frames come in on the topics instead
 public:
  void start() override {}
  void stop() override {}
  void connect() override {}
  void disconnect() override {}
  [[nodiscard]] bool is_connected() const override { return true; }
  [[nodiscard]] std::optional<realsense_srf::RealSenseImage> take_color() override { return std::nullopt; }
  [[nodiscard]] std::optional<realsense_srf::RealSenseImage> take_depth() override { return std::nullopt; }
  [[nodiscard]] realsense_srf::RealSenseStats stats() const override { return {}; }
};

srf_engine::msgs::Image color(double stamp, std::uint8_t r, std::uint8_t g, std::uint8_t b) {
  srf_engine::msgs::Image image;
  image.header = {stamp, "camera_color_optical_frame"};
  image.width = 8, image.height = 6, image.encoding = "rgb8", image.step = 24;
  for (int i = 0; i < 48; ++i) image.data.insert(image.data.end(), {r, g, b});
  return image;
}

class FrameCamera final : public realsense_srf::RealSenseCamera {  // a new frame on every take
 public:
  void start() override {}
  void stop() override {}
  void connect() override {}
  void disconnect() override {}
  [[nodiscard]] bool is_connected() const override { return true; }
  [[nodiscard]] std::optional<realsense_srf::RealSenseImage> take_color() override { return frame("rgb8", 3); }
  [[nodiscard]] std::optional<realsense_srf::RealSenseImage> take_depth() override { return frame("16UC1", 2); }
  [[nodiscard]] realsense_srf::RealSenseStats stats() const override { return {}; }

 private:
  static realsense_srf::RealSenseImage frame(const char* encoding, std::uint32_t bytes) {
    realsense_srf::RealSenseImage image;
    image.width = 2, image.height = 2, image.encoding = encoding, image.step = 2 * bytes;
    image.data.assign(4 * bytes, 0);
    return image;
  }
};

namespace rcl = srf_engine::msgs::rcl_interfaces;
rcl::Parameter double_parameter(const char* name, double value) {
  rcl::Parameter p;
  p.name = name;
  p.value.type = static_cast<std::uint8_t>(rcl::ParameterType::Double);
  p.value.double_value = value;
  return p;
}

}  // namespace

SRF_TEST(realsense_node_periods_live_topics_read_only) {  // ROS 2: period / depth_period take effect, topics are read-only
  auto time = std::make_shared<srf_engine::SimulatedTimeSource>();
  srf_engine::Context::Options options;
  options.time_source = time;
  srf_engine::Context context(options);
  std::atomic<int> colors{0}, depths{0};
  auto color_sub = context.topics().subscribe<srf_engine::msgs::Image>("camera/color/image_raw", [&](const srf_engine::msgs::Image&) { ++colors; });
  auto depth_sub = context.topics().subscribe<srf_engine::msgs::Image>("camera/depth/image_rect_raw", [&](const srf_engine::msgs::Image&) { ++depths; });
  FrameCamera camera;
  realsense_srf::RealSenseNode node(context, camera);
  srf_engine::Node client(context, "realsense_param_client");
  CHECK(context.sensors().start());
  const auto run_one_second = [&] {
    colors = 0, depths = 0;
    for (int i = 0; i < 200; ++i) time->advance(0.005);
    std::this_thread::sleep_for(std::chrono::milliseconds(50));  // let the subscriptions drain
  };
  run_one_second();  // defaults: 30 Hz color, depth every 0.2 s
  CHECK(colors.load() <= 35);
  CHECK(depths.load() <= 7);

  rcl::SetParametersRequest request;
  request.parameters = {double_parameter("period", 0.01), double_parameter("depth_period", 0.05)};
  rcl::Parameter topic;
  topic.name = "color_topic";
  topic.value.type = static_cast<std::uint8_t>(rcl::ParameterType::String);
  topic.value.string_value = "other";
  request.parameters.push_back(topic);
  const auto response = client.call_service<rcl::SetParametersRequest, rcl::SetParametersResponse>("realsense/set_parameters", request);
  CHECK_EQ(3U, response.results.size());
  if (response.results.size() == 3) {
    CHECK(response.results[0].successful);
    CHECK(response.results[1].successful);
    CHECK(!response.results[2].successful);
    CHECK(response.results[2].reason.find("읽기 전용") != std::string::npos);
  }
  run_one_second();  // 100 Hz polls; depth every 4th poll (0.75 × 0.05 s)
  CHECK(colors.load() >= 80);
  CHECK(depths.load() >= 15);
  context.sensors().stop();
  context.shutdown();
}

SRF_TEST(realsense_node_pairs_depth_with_the_color_of_its_stamp) {
  srf_engine::Context context;
  std::atomic<std::uint32_t> first_color{0};
  auto sub = context.topics().subscribe<srf_engine::msgs::PointCloud2>("camera/depth/color/points", [&](const srf_engine::msgs::PointCloud2& m) {
    if (m.width == 0 || m.data.size() < 16) return;
    std::uint32_t rgb = 0;
    std::memcpy(&rgb, m.data.data() + 12, 4);
    first_color = rgb;
  });
  NoCamera camera;
  realsense_srf::RealSenseNode node(context, camera, "realsense",
                                    {{"pointcloud", true}, {"color_hfov_deg", 60.0}, {"depth_hfov_deg", 60.0}, {"depth_vfov_deg", 47.0}});
  srf_engine::Node helper(context, "helper");
  srf_tf::StaticTransformBroadcaster tf(helper);  // both lenses at the same place
  srf_engine::msgs::TransformStamped t;
  t.header.frame_id = "camera_color_optical_frame";
  t.child_frame_id = "camera_depth_optical_frame";
  tf.send_transform(t);

  srf_engine::msgs::Image depth;
  depth.header = {1.0, "camera_depth_optical_frame"};
  depth.width = 8, depth.height = 6, depth.encoding = "16UC1", depth.step = 16;
  for (int i = 0; i < 48; ++i) depth.data.insert(depth.data.end(), {0xE8, 0x03});  // 1000 mm
  // Red was captured with the depth frame; blue is newer and arrives last — the cloud must still be red
  context.topics().publish("camera/color/image_raw", color(1.0, 255, 0, 0));
  context.topics().publish("camera/color/image_raw", color(1.1, 0, 0, 255));
  context.topics().publish("camera/depth/image_rect_raw", depth);
  for (int i = 0; i < 100 && first_color.load() == 0; ++i) std::this_thread::sleep_for(std::chrono::milliseconds(10));
  CHECK_EQ(0xFF0000u, first_color.load());
}

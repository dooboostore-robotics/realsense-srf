// RealSenseNode point cloud: each depth frame is paired with the color frame of its own stamp, not the latest one
#include <atomic>
#include <chrono>
#include <cstring>
#include <optional>
#include <thread>
#include <vector>

#include "realsense_srf/nodes/realsense_node.hpp"
#include "realsense_srf/hardware/realsense_base_hardware.hpp"
#include "srf_engine/cloud_io.hpp"
#include "srf_engine/device/device_manager.hpp"
#include "srf_engine/time/simulated_time_source.hpp"
#include "test_framework.hpp"

namespace {

class NoCameraBase : public realsense_srf::RealSenseBaseHardware {  // frames come in on the topics instead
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
class NoCamera final : public NoCameraBase {};

srf_engine::msgs::Image color(double stamp, std::uint8_t r, std::uint8_t g, std::uint8_t b) {
  srf_engine::msgs::Image image;
  image.header = {stamp, "camera_color_optical_frame"};
  image.width = 8, image.height = 6, image.encoding = "rgb8", image.step = 24;
  for (int i = 0; i < 48; ++i) image.data.insert(image.data.end(), {r, g, b});
  return image;
}

class FrameCamera final : public realsense_srf::RealSenseBaseHardware {  // a new frame on every take
 public:
  void start() override {}
  void stop() override {}
  void connect() override {}
  void disconnect() override {}
  [[nodiscard]] bool is_connected() const override { return true; }
  [[nodiscard]] std::optional<realsense_srf::RealSenseImage> take_color() override { return frame("rgb8", 3); }
  [[nodiscard]] std::optional<realsense_srf::RealSenseImage> take_depth() override { return frame("16UC1", 2); }
  [[nodiscard]] realsense_srf::RealSenseStats stats() const override {
    realsense_srf::RealSenseStats stats;
    stats.running = true;  // publishes diagnostics
    return stats;
  }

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
  CHECK(context.devices().start());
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
    CHECK(response.results[2].reason.find("read-only") != std::string::npos);
  }
  run_one_second();  // 100 Hz polls; depth every 4th poll (0.75 × 0.05 s)
  CHECK(colors.load() >= 80);
  CHECK(depths.load() >= 15);
  context.devices().stop();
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

SRF_TEST(realsense_node_camera_name_prefixes_topics_and_frames) {  // ROS realsense2_camera camera_name: two cameras on one robot
  srf_engine::Context context;
  NoCamera front_camera, rear_camera;
  realsense_srf::RealSenseNode front(context, front_camera, "camera_front", {{"camera_name", std::string("camera_front")}});
  realsense_srf::RealSenseNode rear(context, rear_camera, "camera_rear", {{"camera_name", std::string("camera_rear")}, {"color_frame", std::string("rear_rgb")}});
  CHECK_EQ(std::string("camera_front/color/image_raw"), front.get_parameter_as<std::string>("color_topic"));
  CHECK_EQ(std::string("camera_front/depth/image_rect_raw"), front.get_parameter_as<std::string>("depth_topic"));
  CHECK_EQ(std::string("camera_front/depth/color/points"), front.get_parameter_as<std::string>("pointcloud_topic"));
  CHECK_EQ(std::string("camera_front_depth_optical_frame"), front.get_parameter_as<std::string>("depth_frame"));
  CHECK_EQ(std::string("rear_rgb"), rear.get_parameter_as<std::string>("color_frame"));  // given explicitly: wins
  CHECK_EQ(std::string("camera_rear_depth_optical_frame"), rear.get_parameter_as<std::string>("depth_frame"));
}

SRF_TEST(realsense_node_colours_the_cloud_with_the_units_own_calibration) {  // the colour lens centre is 2 px off: the ideal pinhole would colour every shape from 2 px beside it
  class Calibrated final : public NoCameraBase {
   public:
    [[nodiscard]] std::optional<realsense_srf::CameraCalibration> calibration() const override {
      realsense_srf::CameraCalibration k;
      k.depth = {8, 6, 8.0, 8.0, 3.5, 2.5};
      k.color = {8, 6, 8.0, 8.0, 5.5, 2.5};
      return k;
    }
  } camera;
  srf_engine::Context context;
  std::atomic<int> red{-1};
  auto cloud_sub = context.topics().subscribe<srf_engine::msgs::PointCloud2>("camera/depth/color/points", [&](const srf_engine::msgs::PointCloud2& cloud) {
    std::vector<std::array<float, 3>> points;
    std::vector<std::array<std::uint8_t, 3>> colors;
    if (srf_engine::read_cloud(cloud, points, colors)) red = static_cast<int>(std::count_if(colors.begin(), colors.end(), [](const auto& c) { return c[0] > 200 && c[2] < 50; }));
  });
  realsense_srf::RealSenseNode node(context, camera, "realsense", {{"pointcloud", true}});
  srf_engine::Node helper(context, "helper");
  srf_tf::StaticTransformBroadcaster tf(helper);
  srf_engine::msgs::TransformStamped t;
  t.header.frame_id = "camera_color_optical_frame";
  t.child_frame_id = "camera_depth_optical_frame";
  tf.send_transform(t);
  auto rgb = color(1.0, 0, 0, 255);
  for (int v = 0; v < 6; ++v)
    for (int u = 0; u < 4; ++u) rgb.data[static_cast<std::size_t>((v * 8 + u) * 3)] = 255, rgb.data[static_cast<std::size_t>((v * 8 + u) * 3 + 2)] = 0;  // left half red
  srf_engine::msgs::Image depth;
  depth.header = {1.0, "camera_depth_optical_frame"};
  depth.width = 8, depth.height = 6, depth.encoding = "16UC1", depth.step = 16;
  for (int i = 0; i < 48; ++i) depth.data.insert(depth.data.end(), {0xE8, 0x03});  // 1 m
  for (int i = 0; i < 200 && red < 0; ++i) {
    helper.publish("camera/color/image_raw", rgb);
    helper.publish("camera/depth/image_rect_raw", depth);
    std::this_thread::sleep_for(std::chrono::milliseconds(5));
  }
  CHECK_EQ(12, red.load());  // columns 0 · 1 of the shape are red, not 0 – 3
  context.shutdown();
}

SRF_TEST(realsense_node_publishes_the_lens_of_each_image) {  // the calibration is for 16x12; the image is 8x6 — the info must fit the image
  class Calibrated final : public NoCameraBase {
   public:
    [[nodiscard]] std::optional<realsense_srf::CameraCalibration> calibration() const override {
      realsense_srf::CameraCalibration k;
      k.color = {16, 12, 20.0, 20.0, 9.5, 5.5};
      k.color_distortion.coeffs[0] = 0.1;
      return k;
    }
  } camera;
  srf_engine::Context::Options options;
  options.executor_threads = 0;
  srf_engine::Context context(options);
  int count = 0;
  srf_engine::msgs::CameraInfo info;
  auto sub = context.topics().subscribe<srf_engine::msgs::CameraInfo>("camera/color/camera_info", [&](const srf_engine::msgs::CameraInfo& m) { ++count, info = m; });
  realsense_srf::RealSenseNode node(context, camera, "realsense");
  srf_engine::Node helper(context, "helper");
  helper.publish("camera/color/image_raw", color(1.5, 0, 0, 0));
  CHECK_EQ(1, count);
  CHECK(info.header.stamp == 1.5 && info.header.frame_id == "camera_color_optical_frame" && info.width == 8 && info.height == 6);
  CHECK_NEAR(10.0, info.k[0], 1e-9);
  CHECK_NEAR(4.5, info.k[2], 1e-9);
  CHECK(info.distortion_model == "plumb_bob" && info.d.size() == 5 && info.d[0] == 0.1);
  node.set_parameter("enable_color_info", false);
  helper.publish("camera/color/image_raw", color(1.6, 0, 0, 0));
  CHECK_EQ(1, count);
}

SRF_TEST(realsense_node_remapped_images_still_make_the_point_cloud) {  // the sensor and the node's own subscriptions must move together
  auto time = std::make_shared<srf_engine::SimulatedTimeSource>();
  srf_engine::Context::Options options;
  options.time_source = time;
  options.remappings = {{"camera/color/image_raw", "front/rgb"}, {"camera/depth/image_rect_raw", "front/depth"}, {"diagnostics", "front/diagnostics"}};
  srf_engine::Context context(options);
  std::atomic<int> colors{0}, depths{0}, clouds{0}, health{0};
  auto color_sub = context.topics().subscribe<srf_engine::msgs::Image>("front/rgb", [&](const srf_engine::msgs::Image&) { ++colors; });
  auto depth_sub = context.topics().subscribe<srf_engine::msgs::Image>("front/depth", [&](const srf_engine::msgs::Image&) { ++depths; });
  auto cloud_sub = context.topics().subscribe<srf_engine::msgs::PointCloud2>("camera/depth/color/points", [&](const srf_engine::msgs::PointCloud2&) { ++clouds; });
  auto health_sub = context.topics().subscribe<srf_engine::msgs::DiagnosticArray>("front/diagnostics", [&](const srf_engine::msgs::DiagnosticArray& m) {
    for (const auto& status : m.status) health += status.name == "RealSense D435";
  });
  FrameCamera camera;
  realsense_srf::RealSenseNode node(context, camera, "realsense", {{"pointcloud", true}});
  srf_engine::Node helper(context, "helper");
  srf_tf::StaticTransformBroadcaster tf(helper);
  srf_engine::msgs::TransformStamped t;
  t.header.frame_id = "camera_color_optical_frame";
  t.child_frame_id = "camera_depth_optical_frame";
  tf.send_transform(t);
  CHECK(context.devices().start());
  for (int i = 0; i < 300 && (clouds.load() == 0 || health.load() == 0); ++i) {
    time->advance(0.01);
    std::this_thread::sleep_for(std::chrono::milliseconds(5));  // the cloud is made on its own thread
  }
  CHECK(colors.load() > 0);
  CHECK(depths.load() > 0);
  CHECK(clouds.load() > 0);
  CHECK(health.load() > 0);
  for (const auto& info : context.topics().topic_info()) CHECK(info.topic != "camera/color/image_raw" && info.topic != "camera/depth/image_rect_raw" && info.topic != "diagnostics");
  context.devices().stop();
  context.shutdown();
}

// RealSenseNode point cloud: each depth frame is paired with the color frame of its own stamp, not the latest one
#include <atomic>
#include <chrono>
#include <cstring>
#include <optional>
#include <thread>

#include "realsense_srf/nodes/realsense_node.hpp"
#include "realsense_srf/realsense_camera.hpp"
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

}  // namespace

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

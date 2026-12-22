// make_point_cloud: depth pixels → 3D points in the depth frame, colored from the color image; JPEG decode round trip
#include <cstring>
#include <vector>

#include "realsense_srf/frame_encode.hpp"
#include "realsense_srf/point_cloud.hpp"
#include "test_framework.hpp"

SRF_TEST(point_cloud_projects_and_colors_depth) {
  // 4x2 depth, 2x2 color with the same optical axis; the color lens sees only the middle of the depth image
  realsense_srf::CameraIntrinsics depth{4, 2, 2.0, 2.0, 2.0, 1.0};
  realsense_srf::CameraIntrinsics color{2, 2, 2.0, 2.0, 1.0, 1.0};
  std::vector<std::uint16_t> mm = {1000, 1000, 1000, 1000,  //
                                   1000, 0, 2000, 1000};    // one hole
  std::vector<std::uint8_t> rgb = {255, 0, 0, 0, 255, 0,    // red   green
                                   0, 0, 255, 9, 8, 7};     // blue  (9,8,7)
  const auto cloud = realsense_srf::make_point_cloud(mm, depth, rgb, color, {});
  CHECK_EQ(16u, cloud.point_step);
  CHECK_EQ(std::size_t{4}, cloud.fields.size());
  CHECK(cloud.is_dense);
  // u=0 and u=3 land outside the 2-px color image, u=1 v=1 is a hole → 3 points
  CHECK_EQ(3u, cloud.width);
  CHECK_EQ(std::size_t{3 * 16}, cloud.data.size());
  if (cloud.data.size() != 3 * 16) return;
  float p[3];
  std::uint32_t c = 0;
  std::memcpy(p, cloud.data.data(), 12);  // u=1 v=0, 1 m
  std::memcpy(&c, cloud.data.data() + 12, 4);
  CHECK_NEAR(-0.5, p[0], 1e-6);
  CHECK_NEAR(-0.5, p[1], 1e-6);
  CHECK_NEAR(1.0, p[2], 1e-6);
  CHECK_EQ(0xFF0000u, c);  // color pixel (0,0) red
  std::memcpy(p, cloud.data.data() + 32, 12);  // u=2 v=1, 2 m → color pixel (1,1)
  std::memcpy(&c, cloud.data.data() + 32 + 12, 4);
  CHECK_NEAR(0.0, p[0], 1e-6);
  CHECK_NEAR(2.0, p[2], 1e-6);
  CHECK_EQ(0x090807u, c);
}

SRF_TEST(point_cloud_keeps_points_without_texture_when_asked) {  // ROS realsense2_camera pointcloud.allow_no_texture_points: rgb 0
  realsense_srf::CameraIntrinsics depth{4, 1, 2.0, 2.0, 2.0, 0.0}, color{2, 1, 2.0, 2.0, 1.0, 0.0};  // the color lens sees the middle two pixels
  const std::vector<std::uint16_t> mm = {1000, 1000, 1000, 0};
  const std::vector<std::uint8_t> rgb = {1, 2, 3, 4, 5, 6};
  CHECK_EQ(2u, realsense_srf::make_point_cloud(mm, depth, rgb, color, {}).width);
  const auto cloud = realsense_srf::make_point_cloud(mm, depth, rgb, color, {}, {}, 0.0, true);
  CHECK_EQ(3u, cloud.width);  // the hole stays out
  if (cloud.width != 3) return;
  std::uint32_t c[2];
  std::memcpy(&c[0], cloud.data.data() + 12, 4), std::memcpy(&c[1], cloud.data.data() + 16 + 12, 4);
  CHECK_EQ(0u, c[0]);
  CHECK_EQ(0x010203u, c[1]);
}

SRF_TEST(point_cloud_jpeg_decode_round_trip) {
  std::vector<std::uint8_t> rgb(16 * 8 * 3, 200);
  const auto jpeg = realsense_srf::encode_jpeg_rgb(rgb.data(), 16, 8, 16 * 3, 95);
  int w = 0, h = 0;
  const auto back = realsense_srf::decode_jpeg_rgb(jpeg.data(), jpeg.size(), w, h);
  CHECK_EQ(16, w);
  CHECK_EQ(8, h);
  CHECK_EQ(rgb.size(), back.size());
  if (!back.empty()) CHECK_NEAR(200.0, back[0], 3.0);
  const std::uint8_t junk[4] = {1, 2, 3, 4};
  CHECK(realsense_srf::decode_jpeg_rgb(junk, sizeof(junk), w, h).empty());
}

SRF_TEST(point_cloud_drops_points_the_color_lens_cannot_see) {
  // Color lens 5 cm to the right of the depth lens. A near object (0.3 m) and the floor (1 m) behind it land on the
  // same color pixel: the floor point there is hidden from the color lens and must not take the object's color.
  realsense_srf::CameraIntrinsics depth{8, 1, 4.0, 4.0, 4.0, 0.5};
  realsense_srf::CameraIntrinsics color{8, 1, 4.0, 4.0, 4.0, 0.5};
  realsense_srf::CameraExtrinsics shift;
  shift.t[0] = -0.05;  // p_color = p_depth - 5 cm in x
  // u=3 at 0.3 m covers color x 1.83 … 2.83 (pixels 2 and 3). u=2 at 1 m lands on x = 4·(-0.5 - 0.05) + 4 = 1.8 → pixel 2,
  // behind the near point.
  std::vector<std::uint16_t> mm = {0, 0, 1000, 300, 0, 0, 0, 0};
  std::vector<std::uint8_t> rgb(8 * 3, 50);
  const auto cloud = realsense_srf::make_point_cloud(mm, depth, rgb, color, shift);
  CHECK_EQ(1u, cloud.width);  // only the near point
  if (cloud.width != 1) return;
  float p[3];
  std::memcpy(p, cloud.data.data(), 12);
  CHECK_NEAR(0.3, p[2], 1e-6);
}

SRF_TEST(point_cloud_drops_points_behind_the_color_mask) {
  // Same lenses; the left half of the color image is the robot's gripper (no depth of its own)
  realsense_srf::CameraIntrinsics k{4, 1, 2.0, 2.0, 2.0, 0.5};
  std::vector<std::uint16_t> mm = {1000, 1000, 1000, 1000};
  std::vector<std::uint8_t> rgb(4 * 3, 90);
  const std::vector<realsense_srf::Polygon> gripper = {{{0, 0}, {500, 0}, {500, 1000}, {0, 1000}}};
  CHECK_EQ(4u, realsense_srf::make_point_cloud(mm, k, rgb, k, {}).width);
  CHECK_EQ(2u, realsense_srf::make_point_cloud(mm, k, rgb, k, {}, gripper).width);
}

SRF_TEST(point_cloud_mask_shadow_hides_the_band_left_of_the_mask) {
  // The gripper is the rightmost quarter: the stereo shadow (a quarter of the width) left of it goes too, the rest stays
  realsense_srf::CameraIntrinsics k{4, 1, 2.0, 2.0, 2.0, 0.5};
  std::vector<std::uint16_t> mm = {1000, 1000, 1000, 1000};
  std::vector<std::uint8_t> rgb(4 * 3, 90);
  const std::vector<realsense_srf::Polygon> gripper = {{{750, 0}, {1000, 0}, {1000, 1000}, {750, 1000}}};
  CHECK_EQ(3u, realsense_srf::make_point_cloud(mm, k, rgb, k, {}, gripper).width);
  CHECK_EQ(2u, realsense_srf::make_point_cloud(mm, k, rgb, k, {}, gripper, 0.25).width);
}

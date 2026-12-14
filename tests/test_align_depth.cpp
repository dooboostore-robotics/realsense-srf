// depth → color alignment (align_depth_to_color)
#include "realsense_srf/align_depth.hpp"
#include "test_framework.hpp"

using realsense_srf::align_depth_to_color;
using realsense_srf::CameraExtrinsics;
using realsense_srf::CameraIntrinsics;
using realsense_srf::stereo_shadow;

SRF_TEST(align_depth_identity_fills_without_holes) {
  const CameraIntrinsics k{4, 3, 2.0, 2.0, 1.5, 1.0};
  const std::vector<std::uint16_t> depth(12, 700);
  CHECK(align_depth_to_color(depth, k, k, CameraExtrinsics{}) == depth);
}

SRF_TEST(align_depth_shift_nearest_and_holes) {
  // Same intrinsics, color 0.1 m left of depth (t.x = +0.1): a point at z 1 m shifts fx·0.1/1 = 2 px right
  const CameraIntrinsics k{6, 1, 20.0, 20.0, 2.5, 0.0};
  CameraExtrinsics e;
  e.t[0] = 0.1;
  const auto out = align_depth_to_color({1000, 0, 0, 0, 0, 0}, k, k, e);
  CHECK_EQ(0, out[0]);  // empty pixels are 0
  CHECK_EQ(1000, out[2]);
  CHECK_EQ(1000, out[3]);  // rounded corners, inclusive (overlaps one cell like librealsense)
  CHECK_EQ(0, out[5]);
  // Two points on one pixel: nearest wins (z 0.5 m shifts 4 px, z 1 m shifts 2 px, both land on 4)
  const auto near = align_depth_to_color({500, 0, 1000, 0, 0, 0}, k, k, e);
  CHECK_EQ(500, near[4]);
  // Behind the camera / off-screen is dropped
  e.t[2] = -2.0;
  CHECK_EQ(0, align_depth_to_color({1000, 0, 0, 0, 0, 0}, k, k, e)[2]);
}

SRF_TEST(stereo_shadow_left_of_near_object_and_left_band) {
  // fx 100, B 0.05: disparity 5 px at 1 m, 50 px at 0.1 m. A 0.1 m object (u 60~69) occludes a 1 m floor
  std::vector<double> row(100, 1000.0);
  for (int u = 60; u < 70; ++u) row[static_cast<std::size_t>(u)] = 100.0;
  stereo_shadow(row, 100, 1, 100.0);
  CHECK_EQ(0.0, row[2]);      // left band: u_r = 2 − 5 < 0
  CHECK_EQ(1000.0, row[14]);  // u_r 9: right next to the object (right IR 10~19), visible
  CHECK_EQ(0.0, row[15]);     // shadow: u 15~24 (u_r 10~19) is behind the object in the right IR
  CHECK_EQ(0.0, row[24]);
  CHECK_EQ(1000.0, row[25]);
  CHECK_EQ(1000.0, row[50]);  // left of the object but visible to the right IR: kept
  CHECK_EQ(100.0, row[65]);   // the object itself stays
  CHECK_EQ(1000.0, row[80]);  // right of the object: kept
}

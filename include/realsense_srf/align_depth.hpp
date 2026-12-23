#pragma once
// depth → color alignment (same method as ROS realsense aligned_depth_to_color / librealsense align; pure function shared by the engine node and the sim dataset tool):
// Project each depth pixel's two corners (u±0.5, v±0.5) at its depth to 3D → color_from_depth → color intrinsics, then fill the rounded rectangle between them (inclusive).
// Inclusive ends overlap neighbouring depth pixels by one cell (as librealsense does) — a half-open range turns 0.1 px noise gaps into vertical hole lines.
// Several points on one color pixel: nearest wins; empty pixels are 0 (no hole filling). Values are the raw depth values (mm, like librealsense).
#include <cstdint>
#include <string>
#include <vector>

namespace realsense_srf {

struct CameraIntrinsics {
  int width = 0, height = 0;
  double fx = 0.0, fy = 0.0, cx = 0.0, cy = 0.0;
  bool operator==(const CameraIntrinsics&) const = default;
};

// color_from_depth: p_color = r · p_depth + t (r row-major 3x3, t in m)
struct CameraExtrinsics {
  double r[9] = {1, 0, 0, 0, 1, 0, 0, 0, 1};
  double t[3] = {0, 0, 0};
  bool operator==(const CameraExtrinsics&) const = default;
};

// Lens distortion as librealsense reports it. Kept for recordings; the point cloud does not undistort (a D435 reports zeros)
struct LensDistortion {
  std::string model = "None";  // rs2_distortion_to_string
  double coeffs[5] = {0, 0, 0, 0, 0};
  bool operator==(const LensDistortion&) const = default;
};

// What the unit itself says (factory calibration, stored in the camera), for the running stream sizes
struct CameraCalibration {
  CameraIntrinsics depth, color;
  CameraExtrinsics color_from_depth;
  LensDistortion depth_distortion{}, color_distortion{};
  bool operator==(const CameraCalibration&) const = default;
};

std::vector<std::uint16_t> align_depth_to_color(const std::vector<std::uint16_t>& depth_mm, const CameraIntrinsics& depth,
                                                const CameraIntrinsics& color, const CameraExtrinsics& color_from_depth);

// Make simulated depth look like a real D435 (used by the sim's d435_depth.hpp render_depth)
constexpr double kStereoBaseline = 0.050;  // left IR ↔ right IR (D435 50 mm; right IR is at optical +x)

// Points the right IR can't see can't be stereo-matched and become 0 (real D435: wide shadow left of the gripper and near objects, band at the left edge).
// Per row, shift to right-IR pixel u_r = u − fx·B/z to build a right-IR z-buffer (filling between connected surfaces); points behind it, or with u_r < 0, become 0.
// Also occludes what is too close to return depth below Min-Z (the gripper), so call it before Min-Z filtering
void stereo_shadow(std::vector<double>& mm, int width, int height, double fx);

}  // namespace realsense_srf

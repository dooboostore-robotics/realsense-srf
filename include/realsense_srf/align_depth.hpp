#pragma once
// depth → color alignment (same method as ROS realsense aligned_depth_to_color / librealsense align; pure function shared by the engine node and the sim dataset tool):
// Project each depth pixel's two corners (u±0.5, v±0.5) at its depth to 3D → color_from_depth → color intrinsics, then fill the rounded rectangle between them (inclusive).
// Inclusive ends overlap neighbouring depth pixels by one cell (as librealsense does) — a half-open range turns 0.1 px noise gaps into vertical hole lines.
// Several points on one color pixel: nearest wins; empty pixels are 0 (no hole filling). Values are the raw depth values (mm, like librealsense).
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <vector>

namespace realsense_srf {

struct CameraIntrinsics {
  int width = 0, height = 0;
  double fx = 0.0, fy = 0.0, cx = 0.0, cy = 0.0;
};

// color_from_depth: p_color = r · p_depth + t (r row-major 3x3, t in m)
struct CameraExtrinsics {
  double r[9] = {1, 0, 0, 0, 1, 0, 0, 0, 1};
  double t[3] = {0, 0, 0};
};

inline std::vector<std::uint16_t> align_depth_to_color(const std::vector<std::uint16_t>& depth_mm, const CameraIntrinsics& depth,
                                                       const CameraIntrinsics& color, const CameraExtrinsics& color_from_depth) {
  std::vector<std::uint16_t> out(static_cast<std::size_t>(color.width) * static_cast<std::size_t>(color.height), 0);
  const auto& r = color_from_depth.r;
  const auto& t = color_from_depth.t;
  const auto project = [&](double u, double v, double z, double& px, double& py) {
    const double x = (u - depth.cx) / depth.fx * z, y = (v - depth.cy) / depth.fy * z;
    const double cz = r[6] * x + r[7] * y + r[8] * z + t[2];
    if (cz <= 1e-6) return false;
    px = color.fx * (r[0] * x + r[1] * y + r[2] * z + t[0]) / cz + color.cx;
    py = color.fy * (r[3] * x + r[4] * y + r[5] * z + t[1]) / cz + color.cy;
    return true;
  };
  for (int v = 0; v < depth.height; ++v) {
    for (int u = 0; u < depth.width; ++u) {
      const std::uint16_t mm = depth_mm[static_cast<std::size_t>(v) * static_cast<std::size_t>(depth.width) + static_cast<std::size_t>(u)];
      if (mm == 0) continue;
      double ax = 0, ay = 0, bx = 0, by = 0;
      if (!project(u - 0.5, v - 0.5, mm / 1000.0, ax, ay) || !project(u + 0.5, v + 0.5, mm / 1000.0, bx, by)) continue;
      const int x0 = std::max(0, static_cast<int>(std::floor(std::min(ax, bx) + 0.5)));
      const int y0 = std::max(0, static_cast<int>(std::floor(std::min(ay, by) + 0.5)));
      const int x1 = std::min(color.width - 1, static_cast<int>(std::floor(std::max(ax, bx) + 0.5)));
      const int y1 = std::min(color.height - 1, static_cast<int>(std::floor(std::max(ay, by) + 0.5)));
      for (int y = y0; y <= y1; ++y) {
        for (int x = x0; x <= x1; ++x) {
          auto& cell = out[static_cast<std::size_t>(y) * static_cast<std::size_t>(color.width) + static_cast<std::size_t>(x)];
          cell = cell == 0 ? mm : std::min(cell, mm);
        }
      }
    }
  }
  return out;
}

// Make simulated depth look like a real D435 (used by the sim's d435_depth.hpp render_depth)
constexpr double kStereoBaseline = 0.050;  // left IR ↔ right IR (D435 50 mm; right IR is at optical +x)

// Points the right IR can't see can't be stereo-matched and become 0 (real D435: wide shadow left of the gripper and near objects, band at the left edge).
// Per row, shift to right-IR pixel u_r = u − fx·B/z to build a right-IR z-buffer (filling between connected surfaces); points behind it, or with u_r < 0, become 0.
// Also occludes what is too close to return depth below Min-Z (the gripper), so call it before Min-Z filtering
inline void stereo_shadow(std::vector<double>& mm, int width, int height, double fx) {
  std::vector<double> ur(static_cast<std::size_t>(width)), right(static_cast<std::size_t>(width));
  for (int v = 0; v < height; ++v) {
    double* row = mm.data() + static_cast<std::size_t>(v) * static_cast<std::size_t>(width);
    std::fill(right.begin(), right.end(), 1e18);
    for (int u = 0; u < width; ++u) ur[u] = row[u] > 0.0 ? u - fx * kStereoBaseline / (row[u] / 1000.0) : 0.0;
    const auto splat = [&](double a, double b, double z) {
      for (int r = std::max(0, static_cast<int>(std::ceil(a))); r <= std::min(width - 1, static_cast<int>(std::floor(b))); ++r) right[r] = std::min(right[r], z);
    };
    for (int u = 0; u < width; ++u) {
      if (row[u] <= 0.0) continue;
      splat(ur[u] - 0.5, ur[u] + 0.5, row[u]);
      // Fill between neighbours (slanted surfaces, gaps seen only by the right IR) with the far depth — it only hides points behind the far side, so no false shadows
      if (u + 1 < width && row[u + 1] > 0.0) splat(std::min(ur[u], ur[u + 1]), std::max(ur[u], ur[u + 1]), std::max(row[u], row[u + 1]));
    }
    for (int u = 0; u < width; ++u) {
      if (row[u] <= 0.0) continue;
      const long r = std::lround(ur[u]);
      if (r < 0 || (r < width && row[u] > right[r] * 1.02 + 5.0)) row[u] = 0.0;
    }
  }
}

}  // namespace realsense_srf

#include "realsense_srf/align_depth.hpp"

#include <algorithm>
#include <cmath>

namespace realsense_srf {

std::vector<std::uint16_t> align_depth_to_color(const std::vector<std::uint16_t>& depth_mm, const CameraIntrinsics& depth,
                                                const CameraIntrinsics& color, const CameraExtrinsics& color_from_depth) {
  std::vector<std::uint16_t> out(static_cast<std::size_t>(color.width) * static_cast<std::size_t>(color.height), 0);
  const auto& r = color_from_depth.r;
  const auto& t = color_from_depth.t;
  // 픽셀 모서리 (k - 0.5) 의 방향은 열 · 행마다 같다: 픽셀마다 나누지 않게 미리 (값은 그 자리에서 나눈 것과 같다)
  std::vector<double> xn(static_cast<std::size_t>(depth.width) + 1), yn(static_cast<std::size_t>(depth.height) + 1);
  for (int k = 0; k <= depth.width; ++k) xn[static_cast<std::size_t>(k)] = (k - 0.5 - depth.cx) / depth.fx;
  for (int k = 0; k <= depth.height; ++k) yn[static_cast<std::size_t>(k)] = (k - 0.5 - depth.cy) / depth.fy;
  const auto project = [&](double xn_, double yn_, double z, double& px, double& py) {
    const double x = xn_ * z, y = yn_ * z;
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
      const double z = mm / 1000.0;
      if (!project(xn[static_cast<std::size_t>(u)], yn[static_cast<std::size_t>(v)], z, ax, ay) ||
          !project(xn[static_cast<std::size_t>(u) + 1], yn[static_cast<std::size_t>(v) + 1], z, bx, by)) continue;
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

void stereo_shadow(std::vector<double>& mm, int width, int height, double fx) {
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

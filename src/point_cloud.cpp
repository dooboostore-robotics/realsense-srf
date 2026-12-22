#include "realsense_srf/point_cloud.hpp"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <limits>

namespace realsense_srf {

srf_engine::msgs::PointCloud2 make_point_cloud(const std::vector<std::uint16_t>& depth_mm, const CameraIntrinsics& depth,
                                               const std::vector<std::uint8_t>& rgb, const CameraIntrinsics& color,
                                               const CameraExtrinsics& color_from_depth, const std::vector<Polygon>& color_mask,
                                               double mask_shadow, bool allow_no_texture_points) {
  using srf_engine::msgs::PointField;
  srf_engine::msgs::PointCloud2 cloud;
  cloud.height = 1;
  cloud.point_step = 16;
  cloud.is_dense = true;
  cloud.fields = {{"x", 0, PointField::FLOAT32, 1}, {"y", 4, PointField::FLOAT32, 1}, {"z", 8, PointField::FLOAT32, 1},
                  {"rgb", 12, PointField::FLOAT32, 1}};
  const std::size_t pixels = static_cast<std::size_t>(depth.width) * static_cast<std::size_t>(depth.height);
  if (depth.fx <= 0.0 || depth.fy <= 0.0 || color.fx <= 0.0 || color.fy <= 0.0 || depth_mm.size() != pixels ||
      rgb.size() != static_cast<std::size_t>(color.width) * static_cast<std::size_t>(color.height) * 3) {
    return cloud;
  }
  const double* r = color_from_depth.r;
  const double* t = color_from_depth.t;
  // Pass 1: where every depth point lands in the color image, and the nearest depth per color pixel (z-buffer).
  struct Hit {
    float x, y, z, cz;
    std::int32_t pixel;  // color pixel index, -1 = outside the color image
  };
  std::vector<Hit> hits;
  hits.reserve(pixels / 2);
  const std::size_t color_pixels = static_cast<std::size_t>(color.width) * static_cast<std::size_t>(color.height);
  std::vector<float> nearest(color_pixels, std::numeric_limits<float>::infinity());
  // The robot's own body in the color image counts as nearer than anything: points behind it are hidden
  auto hidden = mask_image(color.width, color.height, color_mask);
  if (const int shadow = static_cast<int>(std::lround(mask_shadow * color.width)); shadow > 0 && !color_mask.empty()) {
    for (int v = 0; v < color.height; ++v) {  // right to left: a masked pixel hides the next `shadow` pixels on its left
      auto* row = hidden.data() + static_cast<std::size_t>(v) * static_cast<std::size_t>(color.width);
      for (int u = color.width - 1, left = 0; u >= 0; --u) {
        if (row[u] != 0) left = shadow;
        else if (left > 0) row[u] = 2, --left;
      }
    }
    for (auto& h : hidden) h = h != 0 ? 1 : 0;
  }
  for (std::size_t i = 0; i < color_pixels; ++i)
    if (hidden[i] != 0) nearest[i] = 0.0F;
  // A depth pixel (pu, pv) at depth z lands in the color image at (nx / qz + cx, ny / qz + cy), where nx, ny and qz are
  // linear in pu and pv. So the pixel's two corners (± half a pixel) come from the centre plus a half-pixel slope: one
  // projection per pixel, not three (this loop runs 230k times a frame; it was the hottest robot-side code in a profile).
  const double ifx = 1.0 / depth.fx, ify = 1.0 / depth.fy;
  const double snx = 0.5 * color.fx * (r[0] * ifx + r[1] * ify), sny = 0.5 * color.fy * (r[3] * ifx + r[4] * ify), sqz = 0.5 * (r[6] * ifx + r[7] * ify);
  for (int v = 0; v < depth.height; ++v) {
    const double yn = (v - depth.cy) * ify;  // y / z
    for (int u = 0; u < depth.width; ++u) {
      const std::uint16_t mm = depth_mm[static_cast<std::size_t>(v) * static_cast<std::size_t>(depth.width) + static_cast<std::size_t>(u)];
      if (mm == 0) continue;
      const double z = mm / 1000.0;
      const double x = (u - depth.cx) * ifx * z, y = yn * z;
      const double cz = r[6] * x + r[7] * y + r[8] * z + t[2];  // color-lens depth
      if (cz <= 0.0) continue;
      const double nx = color.fx * (r[0] * x + r[1] * y + r[2] * z + t[0]), ny = color.fy * (r[3] * x + r[4] * y + r[5] * z + t[1]);
      const double cxf = nx / cz + color.cx, cyf = ny / cz + color.cy;  // color image coordinates (pixel i spans [i - 0.5, i + 0.5))
      const long px = static_cast<long>(std::floor(cxf + 0.5)), py = static_cast<long>(std::floor(cyf + 0.5));
      if (px < 0 || py < 0 || px >= color.width || py >= color.height) {  // no texture
        if (allow_no_texture_points) hits.push_back({static_cast<float>(x), static_cast<float>(y), static_cast<float>(z), static_cast<float>(cz), -1});
        continue;
      }
      const auto pixel = static_cast<std::int32_t>(py * color.width + px);
      hits.push_back({static_cast<float>(x), static_cast<float>(y), static_cast<float>(z), static_cast<float>(cz), pixel});
      // The color pixels this depth pixel covers (its corners projected, as align_depth does) take its depth, so an
      // occluder leaves no gaps between its points
      const double ia = 1.0 / (cz - sqz * z), ib = 1.0 / (cz + sqz * z);
      const double ax = (nx - snx * z) * ia + color.cx, ay = (ny - sny * z) * ia + color.cy;
      const double bx = (nx + snx * z) * ib + color.cx, by = (ny + sny * z) * ib + color.cy;
      const long x0 = std::max(0L, static_cast<long>(std::floor(std::min(ax, bx) + 0.5)));
      const long x1 = std::min(static_cast<long>(color.width) - 1, static_cast<long>(std::ceil(std::max(ax, bx) - 0.5)));
      const long y0 = std::max(0L, static_cast<long>(std::floor(std::min(ay, by) + 0.5)));
      const long y1 = std::min(static_cast<long>(color.height) - 1, static_cast<long>(std::ceil(std::max(ay, by) - 0.5)));
      for (long qy = y0; qy <= y1; ++qy)
        for (long qx = x0; qx <= x1; ++qx) {
          float& n = nearest[static_cast<std::size_t>(qy * color.width + qx)];
          n = std::min(n, static_cast<float>(cz));
        }
    }
  }
  // Pass 2: a point the color lens sees behind something nearer is occluded there — its color pixel shows the occluder,
  // not the point (the "ghost" of a near object painted on the floor behind it). Drop it, as librealsense's occlusion
  // removal does. Tolerance 1 cm + 2 % of the distance keeps neighbouring points of one surface.
  cloud.data.resize(hits.size() * cloud.point_step);
  std::uint8_t* out = cloud.data.data();
  std::uint32_t count = 0;
  for (const Hit& hit : hits) {
    if (hit.pixel >= 0 && hit.cz > nearest[static_cast<std::size_t>(hit.pixel)] + 0.01F + 0.02F * hit.cz) continue;
    constexpr std::uint8_t kNoTexture[3] = {0, 0, 0};
    const std::uint8_t* c = hit.pixel >= 0 ? rgb.data() + static_cast<std::size_t>(hit.pixel) * 3 : kNoTexture;
    const float xyz[3] = {hit.x, hit.y, hit.z};
    const std::uint32_t packed = (std::uint32_t{c[0]} << 16) | (std::uint32_t{c[1]} << 8) | std::uint32_t{c[2]};
    std::memcpy(out, xyz, 12);
    std::memcpy(out + 12, &packed, 4);
    out += cloud.point_step;
    ++count;
  }
  cloud.width = count;
  cloud.row_step = count * cloud.point_step;
  cloud.data.resize(cloud.row_step);
  return cloud;
}

}  // namespace realsense_srf

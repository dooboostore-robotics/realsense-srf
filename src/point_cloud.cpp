#include "realsense_srf/point_cloud.hpp"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <limits>

namespace realsense_srf {

srf_engine::msgs::PointCloud2 make_point_cloud(const std::vector<std::uint16_t>& depth_mm, const CameraIntrinsics& depth,
                                               const std::vector<std::uint8_t>& rgb, const CameraIntrinsics& color,
                                               const CameraExtrinsics& color_from_depth, const std::vector<Polygon>& color_mask) {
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
    std::int32_t pixel;  // color pixel index
  };
  std::vector<Hit> hits;
  hits.reserve(pixels / 2);
  const std::size_t color_pixels = static_cast<std::size_t>(color.width) * static_cast<std::size_t>(color.height);
  std::vector<float> nearest(color_pixels, std::numeric_limits<float>::infinity());
  // The robot's own body in the color image counts as nearer than anything: points behind it are hidden
  const auto hidden = mask_image(color.width, color.height, color_mask);
  for (std::size_t i = 0; i < color_pixels; ++i)
    if (hidden[i] != 0) nearest[i] = 0.0F;
  for (int v = 0; v < depth.height; ++v)
    for (int u = 0; u < depth.width; ++u) {
      const std::uint16_t mm = depth_mm[static_cast<std::size_t>(v) * static_cast<std::size_t>(depth.width) + static_cast<std::size_t>(u)];
      if (mm == 0) continue;
      const double z = mm / 1000.0;
      // depth pixel (pu, pv) at z → color image coordinates (pixel i spans [i - 0.5, i + 0.5)) and color-lens depth
      const auto project = [&](double pu, double pv, double& qx, double& qy) {
        const double x = (pu - depth.cx) / depth.fx * z, y = (pv - depth.cy) / depth.fy * z;
        const double qz = r[6] * x + r[7] * y + r[8] * z + t[2];
        qx = color.fx * (r[0] * x + r[1] * y + r[2] * z + t[0]) / qz + color.cx;
        qy = color.fy * (r[3] * x + r[4] * y + r[5] * z + t[1]) / qz + color.cy;
        return qz;
      };
      double cxf = 0.0, cyf = 0.0;
      const double cz = project(u, v, cxf, cyf);
      if (cz <= 0.0) continue;
      const long px = std::lround(cxf), py = std::lround(cyf);
      if (px < 0 || py < 0 || px >= color.width || py >= color.height) continue;  // no texture → dropped
      const auto pixel = static_cast<std::int32_t>(py * color.width + px);
      const double x = (u - depth.cx) / depth.fx * z, y = (v - depth.cy) / depth.fy * z;
      hits.push_back({static_cast<float>(x), static_cast<float>(y), static_cast<float>(z), static_cast<float>(cz), pixel});
      // The color pixels this depth pixel covers (its corners projected, as align_depth does) take its depth, so an
      // occluder leaves no gaps between its points
      double ax = 0.0, ay = 0.0, bx = 0.0, by = 0.0;
      project(u - 0.5, v - 0.5, ax, ay);
      project(u + 0.5, v + 0.5, bx, by);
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
  // Pass 2: a point the color lens sees behind something nearer is occluded there — its color pixel shows the occluder,
  // not the point (the "ghost" of a near object painted on the floor behind it). Drop it, as librealsense's occlusion
  // removal does. Tolerance 1 cm + 2 % of the distance keeps neighbouring points of one surface.
  cloud.data.resize(hits.size() * cloud.point_step);
  std::uint8_t* out = cloud.data.data();
  std::uint32_t count = 0;
  for (const Hit& hit : hits) {
    if (hit.cz > nearest[static_cast<std::size_t>(hit.pixel)] + 0.01F + 0.02F * hit.cz) continue;
    const std::uint8_t* c = rgb.data() + static_cast<std::size_t>(hit.pixel) * 3;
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

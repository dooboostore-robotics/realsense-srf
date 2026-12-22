#include "realsense_srf/depth_processing.hpp"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <random>

#include "srf_engine/math.hpp"

namespace realsense_srf {
namespace {

constexpr double kPi = 3.14159265358979323846;

srf_engine::msgs::Vector3 deproject(const CameraIntrinsics& k, int x, int y, double z) {
  return {(x - k.cx) * z / k.fx, (y - k.cy) * z / k.fy, z};
}

void mask_out(std::vector<std::uint16_t>& mm, int width, int height, const std::vector<Polygon>& mask) {
  if (mask.empty()) return;
  const auto hidden = mask_image(width, height, mask);
  for (std::size_t i = 0; i < mm.size() && i < hidden.size(); ++i)
    if (hidden[i] != 0) mm[i] = 0;
}

}  // namespace

std::size_t fill_depth_gaps(std::vector<std::uint16_t>& mm, int width, int height, int max_gap, double max_diff_mm) {
  if (max_gap <= 0 || width <= 0 || height <= 0 || mm.size() < static_cast<std::size_t>(width) * static_cast<std::size_t>(height)) return 0;
  std::size_t filled = 0;
  // One line (n cells, step apart): bridge each run of empty cells from the values on both ends
  const auto line = [&](std::size_t start, std::size_t step, int n) {
    int i = 0;
    while (i < n) {
      if (mm[start + static_cast<std::size_t>(i) * step] != 0) {
        ++i;
        continue;
      }
      int j = i;
      while (j < n && mm[start + static_cast<std::size_t>(j) * step] == 0) ++j;  // [i, j) is empty
      if (i > 0 && j < n && j - i <= max_gap) {
        const double a = mm[start + static_cast<std::size_t>(i - 1) * step], b = mm[start + static_cast<std::size_t>(j) * step];
        if (std::abs(a - b) <= max_diff_mm) {
          for (int k = i; k < j; ++k) {
            const double t = static_cast<double>(k - i + 1) / static_cast<double>(j - i + 1);
            mm[start + static_cast<std::size_t>(k) * step] = static_cast<std::uint16_t>(std::lround(a + (b - a) * t));
            ++filled;
          }
        }
      }
      i = j;
    }
  };
  for (int y = 0; y < height; ++y) line(static_cast<std::size_t>(y) * static_cast<std::size_t>(width), 1, width);  // rows
  for (int x = 0; x < width; ++x) line(static_cast<std::size_t>(x), static_cast<std::size_t>(width), height);     // columns
  return filled;
}

std::optional<srf_engine::msgs::Transform> fit_floor(const std::vector<std::uint16_t>& depth_mm, const CameraIntrinsics& camera,
                                              const srf_engine::msgs::Transform& base_from_optical, double floor_z, const BodyBox& body) {
  std::vector<srf_engine::msgs::Vector3> pts;
  for (int y = 0; y < camera.height; y += 4)
    for (int x = 0; x < camera.width; x += 4) {
      const double z = depth_mm[static_cast<std::size_t>(y) * static_cast<std::size_t>(camera.width) + static_cast<std::size_t>(x)] / 1000.0;
      if (z < 0.15 || z > 2.0) continue;
      const auto p = srf_engine::math::apply(base_from_optical, deproject(camera, x, y, z));
      if (std::abs(p.z - floor_z) > 0.06) continue;
      if (body.enabled() && p.x > body.x_min && p.x < body.x_max && std::abs(p.y) < body.y_abs) continue;
      pts.push_back(p);
    }
  if (pts.size() < 200) return std::nullopt;
  const auto sub = [](const srf_engine::msgs::Vector3& a, const srf_engine::msgs::Vector3& b) { return srf_engine::msgs::Vector3{a.x - b.x, a.y - b.y, a.z - b.z}; };
  const auto cross = [](const srf_engine::msgs::Vector3& a, const srf_engine::msgs::Vector3& b) {
    return srf_engine::msgs::Vector3{a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x};
  };
  std::mt19937 rng(7);  // fixed seed: same frame, same answer
  std::uniform_int_distribution<std::size_t> pick(0, pts.size() - 1);
  std::size_t best = 0;
  srf_engine::msgs::Vector3 bn{0, 0, 1}, bp{0, 0, floor_z};
  for (int it = 0; it < 150; ++it) {
    const auto& a = pts[pick(rng)];
    auto n = cross(sub(pts[pick(rng)], a), sub(pts[pick(rng)], a));
    const double len = std::hypot(n.x, n.y, n.z);
    if (len < 1e-6) continue;
    if (n.z < 0) n = {-n.x, -n.y, -n.z};
    n = {n.x / len, n.y / len, n.z / len};
    if (n.z < std::cos(5.0 * kPi / 180.0)) continue;
    std::size_t count = 0;
    for (const auto& p : pts) count += std::abs(n.x * (p.x - a.x) + n.y * (p.y - a.y) + n.z * (p.z - a.z)) < 0.008;
    if (count > best) best = count, bn = n, bp = a;
  }
  if (best * 2 < pts.size()) return std::nullopt;
  // Refine: least squares z = ax + by + c over the inliers
  double sxx = 0, sxy = 0, syy = 0, sx = 0, sy = 0, sn = 0, sxz = 0, syz = 0, sz = 0;
  for (const auto& p : pts) {
    if (std::abs(bn.x * (p.x - bp.x) + bn.y * (p.y - bp.y) + bn.z * (p.z - bp.z)) >= 0.008) continue;
    sxx += p.x * p.x, sxy += p.x * p.y, syy += p.y * p.y, sx += p.x, sy += p.y, sn += 1, sxz += p.x * p.z, syz += p.y * p.z, sz += p.z;
  }
  const double m[3][3] = {{sxx, sxy, sx}, {sxy, syy, sy}, {sx, sy, sn}}, r[3] = {sxz, syz, sz};
  const auto det3 = [](const double k[3][3]) {
    return k[0][0] * (k[1][1] * k[2][2] - k[1][2] * k[2][1]) - k[0][1] * (k[1][0] * k[2][2] - k[1][2] * k[2][0]) +
           k[0][2] * (k[1][0] * k[2][1] - k[1][1] * k[2][0]);
  };
  const double d = det3(m);
  if (std::abs(d) < 1e-12) return std::nullopt;
  double sol[3];
  for (int c = 0; c < 3; ++c) {  // Cramer's rule
    double k[3][3];
    for (int i = 0; i < 3; ++i)
      for (int j = 0; j < 3; ++j) k[i][j] = j == c ? r[i] : m[i][j];
    sol[c] = det3(k) / d;
  }
  const double nl = std::hypot(sol[0], sol[1], 1.0);
  const srf_engine::msgs::Vector3 n{-sol[0] / nl, -sol[1] / nl, 1.0 / nl};
  const auto axis = cross(n, {0, 0, 1});
  const double s = std::hypot(axis.x, axis.y, axis.z), angle = std::asin(std::min(1.0, s));
  if (angle > 5.0 * kPi / 180.0) return std::nullopt;
  srf_engine::msgs::Transform fix;
  fix.rotation = s < 1e-9 ? srf_engine::msgs::Quaternion{0, 0, 0, 1} : srf_engine::math::from_axis_angle({axis.x / s, axis.y / s, axis.z / s}, angle);
  fix.translation = {0, 0, floor_z - srf_engine::math::rotate(fix.rotation, srf_engine::msgs::Vector3{0, 0, sol[2]}).z};  // (0, 0, c) on the plane → floor_z
  if (std::abs(fix.translation.z) > 0.04) return std::nullopt;
  return srf_engine::math::compose(fix, base_from_optical);
}

std::vector<std::uint8_t> mask_image(int width, int height, const std::vector<Polygon>& mask) {
  std::vector<std::uint8_t> out(static_cast<std::size_t>(std::max(width, 0)) * static_cast<std::size_t>(std::max(height, 0)), 0);
  if (mask.empty()) return out;
  // Even-odd rule, one row at a time: where the polygon's edges cross the row, then fill between the crossings. (Testing
  // every pixel against every edge was a fifth of the robot's CPU in a profile: this runs per frame, per image.)
  const auto u_of = [&](long x) { return (static_cast<double>(x) + 0.5) / width * 1000.0; };
  const auto first_at = [&](double c) {  // the first pixel whose centre is not left of c
    long x = std::clamp(static_cast<long>(std::ceil(c * width / 1000.0 - 0.5)), 0L, static_cast<long>(width));
    while (x > 0 && !(u_of(x - 1) < c)) --x;
    while (x < width && u_of(x) < c) ++x;
    return x;
  };
  std::vector<double> cross;
  for (int y = 0; y < height; ++y) {
    const double v = (y + 0.5) / height * 1000.0;
    std::uint8_t* row = out.data() + static_cast<std::size_t>(y) * static_cast<std::size_t>(width);
    for (const auto& poly : mask) {
      if (poly.size() < 3) continue;
      cross.clear();
      for (std::size_t i = 0, j = poly.size() - 1; i < poly.size(); j = i++)
        if ((poly[i][1] > v) != (poly[j][1] > v)) cross.push_back((poly[j][0] - poly[i][0]) * (v - poly[i][1]) / (poly[j][1] - poly[i][1]) + poly[i][0]);
      std::sort(cross.begin(), cross.end());
      // a pixel is inside when an odd number of crossings lie to its right: the spans ending at the last, third last, ... crossing
      for (std::size_t end = cross.size(); end >= 1; end = end >= 2 ? end - 2 : 0) {
        const long from = end >= 2 ? first_at(cross[end - 2]) : 0, to = first_at(cross[end - 1]);
        if (to > from) std::memset(row + from, 1, static_cast<std::size_t>(to - from));
      }
    }
  }
  return out;
}

CameraIntrinsics scaled(const CameraIntrinsics& k, int width, int height) {
  const double sx = static_cast<double>(width) / k.width, sy = static_cast<double>(height) / k.height;
  return {width, height, k.fx * sx, k.fy * sy, (k.cx + 0.5) * sx - 0.5, (k.cy + 0.5) * sy - 0.5};  // pixel centres are at whole numbers
}

CameraIntrinsics pinhole(int width, int height, double hfov_deg, double vfov_deg) {
  CameraIntrinsics k;
  k.width = width, k.height = height;
  k.fx = (width * 0.5) / std::tan(hfov_deg * kPi / 360.0);
  k.fy = vfov_deg > 0.0 ? (height * 0.5) / std::tan(vfov_deg * kPi / 360.0) : k.fx;
  k.cx = width * 0.5, k.cy = height * 0.5;
  return k;
}

std::vector<std::uint16_t> depth_mm_of(const srf_engine::msgs::Image& image) {
  const int w = static_cast<int>(image.width), h = static_cast<int>(image.height);
  const std::size_t step = image.step > 0 ? image.step : static_cast<std::size_t>(w) * 2;
  if (image.encoding != "16UC1" || w <= 0 || h <= 0 || image.data.size() < step * static_cast<std::size_t>(h)) return {};
  std::vector<std::uint16_t> mm(static_cast<std::size_t>(w) * static_cast<std::size_t>(h));
  for (int y = 0; y < h; ++y)
    for (int x = 0; x < w; ++x) {
      const std::size_t at = static_cast<std::size_t>(y) * step + static_cast<std::size_t>(x) * 2;
      mm[static_cast<std::size_t>(y) * static_cast<std::size_t>(w) + static_cast<std::size_t>(x)] =
          static_cast<std::uint16_t>(image.data[at] | (image.data[at + 1] << 8));
    }
  return mm;
}

CameraExtrinsics extrinsics_of(const srf_engine::msgs::Transform& color_from_depth) {
  CameraExtrinsics e;
  const auto o = srf_engine::math::apply(color_from_depth, srf_engine::msgs::Vector3{0, 0, 0});
  for (int col = 0; col < 3; ++col) {
    const auto v = srf_engine::math::apply(color_from_depth, srf_engine::msgs::Vector3{col == 0 ? 1.0 : 0.0, col == 1 ? 1.0 : 0.0, col == 2 ? 1.0 : 0.0});
    e.r[0 * 3 + col] = v.x - o.x, e.r[1 * 3 + col] = v.y - o.y, e.r[2 * 3 + col] = v.z - o.z;
  }
  e.t[0] = o.x, e.t[1] = o.y, e.t[2] = o.z;
  return e;
}

std::optional<ProcessedDepth> process_depth(DepthInput input, const DepthProcessingOptions& options) {
  const auto& dk = input.depth;
  const auto& ck = input.color;
  if (dk.width <= 0 || dk.height <= 0 || ck.width <= 0 || ck.height <= 0 || dk.fx <= 0 || dk.fy <= 0 || ck.fx <= 0 || ck.fy <= 0) return std::nullopt;
  if (input.depth_mm.size() != static_cast<std::size_t>(dk.width) * static_cast<std::size_t>(dk.height)) return std::nullopt;
  auto& mm = input.depth_mm;
  mask_out(mm, dk.width, dk.height, options.mask);
  if (options.max_range_m > 0.0)
    for (auto& v : mm)
      if (v > options.max_range_m * 1000.0) v = 0;
  ProcessedDepth out;
  const auto& base_from_depth = input.base_from_depth;
  auto fixed_depth = base_from_depth;
  if (options.floor_fit)
    if (const auto fixed = fit_floor(mm, dk, base_from_depth, options.floor_z, options.body)) {  // fit on the filtered depth
      fixed_depth = *fixed;
      out.fitted = true;
      const auto& a0 = base_from_depth.rotation;
      const auto& a1 = fixed->rotation;
      out.angle_deg = 2.0 * std::acos(std::min(1.0, std::abs(a0.x * a1.x + a0.y * a1.y + a0.z * a1.z + a0.w * a1.w))) * 180.0 / kPi;
      out.dz_m = fixed->translation.z - base_from_depth.translation.z;
    }
  // The color lens moves with the depth lens (one module): apply the same correction in the base frame
  out.base_from_color = srf_engine::math::compose(srf_engine::math::compose(fixed_depth, srf_engine::math::inverse(base_from_depth)), input.base_from_color);
  if (options.body.enabled()) {  // the robot's own body (whatever the height: base, folded arm)
    const CameraExtrinsics base = extrinsics_of(fixed_depth);  // a matrix once, not a quaternion rotation per pixel (230k pixels a frame)
    for (int y = 0; y < dk.height; ++y)
      for (int x = 0; x < dk.width; ++x) {
        auto& v = mm[static_cast<std::size_t>(y) * static_cast<std::size_t>(dk.width) + static_cast<std::size_t>(x)];
        if (v == 0) continue;
        const auto p = deproject(dk, x, y, v / 1000.0);
        const double qx = base.r[0] * p.x + base.r[1] * p.y + base.r[2] * p.z + base.t[0];
        const double qy = base.r[3] * p.x + base.r[4] * p.y + base.r[5] * p.z + base.t[1];
        if (qx > options.body.x_min && qx < options.body.x_max && std::abs(qy) < options.body.y_abs) v = 0;
      }
  }
  if (options.fill.enabled) out.filled = fill_depth_gaps(mm, dk.width, dk.height, options.fill.max_gap_px, options.fill.max_diff_mm);
  // Align to color (the lenses' relative pose from the two input poses)
  const auto cfd = srf_engine::math::compose(srf_engine::math::inverse(input.base_from_color), base_from_depth);
  out.mm = align_depth_to_color(mm, dk, ck, extrinsics_of(cfd));
  out.width = ck.width, out.height = ck.height;
  return out;
}

}  // namespace realsense_srf

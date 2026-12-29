#include "realsense_srf/simulator/depth_model.hpp"

#include <algorithm>
#include <cmath>

#include "realsense_srf/align_depth.hpp"
#include "srf_simulator/render/gpu_renderer.hpp"

namespace realsense_srf::simulator {

namespace {

// Unit-variance Gaussian field: white noise averaged over a window, as block matching does
std::vector<float> matching_noise(int width, int height, int window_width, int window_height, std::mt19937& rng) {
  const int ww = std::max(1, window_width), wh = std::max(1, window_height), padded = width + ww - 1;
  const double scale = 1.0 / std::sqrt(static_cast<double>(ww) * wh);
  std::normal_distribution<float> normal;
  std::vector<float> white(static_cast<std::size_t>(padded)), rows(static_cast<std::size_t>(width) * static_cast<std::size_t>(height + wh - 1));
  std::vector<float> out(static_cast<std::size_t>(width) * static_cast<std::size_t>(height));
  std::vector<double> column(static_cast<std::size_t>(width), 0.0);
  for (int v = 0; v < height + wh - 1; ++v) {
    float* row = rows.data() + static_cast<std::size_t>(v) * static_cast<std::size_t>(width);
    for (float& value : white) value = normal(rng);
    double sum = 0.0;
    for (int k = 0; k < padded; ++k) {
      sum += white[k];
      if (k >= ww) sum -= white[k - ww];
      if (k >= ww - 1) row[k - ww + 1] = static_cast<float>(sum);
    }
    const float* leaving = v >= wh ? row - static_cast<std::ptrdiff_t>(wh) * width : nullptr;
    float* target = v >= wh - 1 ? out.data() + static_cast<std::size_t>(v - wh + 1) * static_cast<std::size_t>(width) : nullptr;
    for (int u = 0; u < width; ++u) {
      column[u] += row[u] - (leaving != nullptr ? leaving[u] : 0.0F);
      if (target != nullptr) target[u] = static_cast<float>(column[u] * scale);
    }
  }
  return out;
}

// Mean over a (2 r + 1)² window, clipped at the image border
std::vector<float> box_mean(const std::vector<float>& in, int width, int height, int r) {
  const std::size_t stride = static_cast<std::size_t>(width) + 1;
  std::vector<double> sum(stride * (static_cast<std::size_t>(height) + 1), 0.0);
  for (int v = 0; v < height; ++v)
    for (int u = 0; u < width; ++u) {
      const std::size_t i = (static_cast<std::size_t>(v) + 1) * stride + static_cast<std::size_t>(u) + 1;
      sum[i] = in[static_cast<std::size_t>(v * width + u)] + sum[i - 1] + sum[i - stride] - sum[i - stride - 1];
    }
  std::vector<float> out(in.size());
  for (int v = 0; v < height; ++v)
    for (int u = 0; u < width; ++u) {
      const int v0 = std::max(0, v - r), v1 = std::min(height, v + r + 1), u0 = std::max(0, u - r), u1 = std::min(width, u + r + 1);
      const auto at = [&](int y, int x) { return sum[static_cast<std::size_t>(y) * stride + static_cast<std::size_t>(x)]; };
      out[static_cast<std::size_t>(v * width + u)] = static_cast<float>((at(v1, u1) - at(v0, u1) - at(v1, u0) + at(v0, u0)) / ((v1 - v0) * (u1 - u0)));
    }
  return out;
}

// 1 where the image has fine texture for the matching to hold on to, 0 on plain surfaces: RMS of the pixel-size detail over the brightness.
// Real walls (0.005–0.01) and floors (0.02–0.03, both with the sensor's own noise of 0.01) switch between the two noise levels in between (150826 · 181941, checked on 151840 · 182236)
std::vector<float> fine_texture(const std::vector<std::uint8_t>& rgb, int width, int height, int detail, int window) {
  std::vector<float> grey(rgb.size() / 3);
  for (std::size_t i = 0; i < grey.size(); ++i) grey[i] = static_cast<float>(rgb[i * 3] + rgb[i * 3 + 1] + rgb[i * 3 + 2]) / 3.0F;
  auto square = box_mean(grey, width, height, detail);
  for (std::size_t i = 0; i < grey.size(); ++i) square[i] = (grey[i] - square[i]) * (grey[i] - square[i]);
  auto out = box_mean(square, width, height, window);
  const auto brightness = box_mean(grey, width, height, window);
  for (std::size_t i = 0; i < out.size(); ++i) out[i] = std::clamp((std::sqrt(std::max(0.0F, out[i])) / std::max(1.0F, brightness[i]) - 0.010F) / 0.004F, 0.0F, 1.0F);
  return out;
}

// t with P(normal > t) = probability
double normal_tail(double probability) {
  double low = -10.0, high = 10.0;
  for (int i = 0; i < 60; ++i) {
    const double mid = 0.5 * (low + high);
    (0.5 * std::erfc(mid / std::sqrt(2.0)) > probability ? low : high) = mid;
  }
  return low;
}

// Far side of each depth edge (disparity jump > 1 px between neighbours), up to `band` px from it: out = the disparity the pixel would
// have when matched to both sides (nearer to the edge = more of the near side), 0 elsewhere
std::vector<float> edge_mix(const std::vector<float>& disparity, int width, int height, int band) {
  std::vector<float> near(disparity.size(), 0.0F), next, mix(disparity.size(), 0.0F);
  for (int step = 1; step <= band; ++step) {
    const std::vector<float>& from = step == 1 ? disparity : near;
    next = near;
    for (int v = 0; v < height; ++v) {
      for (int u = 0; u < width; ++u) {
        const std::size_t i = static_cast<std::size_t>(v) * static_cast<std::size_t>(width) + static_cast<std::size_t>(u);
        if (disparity[i] <= 0.0F || near[i] > 0.0F) continue;
        float side = 0.0F;
        if (u > 0) side = std::max(side, from[i - 1]);
        if (u + 1 < width) side = std::max(side, from[i + 1]);
        if (v > 0) side = std::max(side, from[i - width]);
        if (v + 1 < height) side = std::max(side, from[i + width]);
        if (side - disparity[i] <= 1.0F) continue;
        next[i] = side;
        mix[i] = disparity[i] + (side - disparity[i]) * static_cast<float>(band + 1 - step) / static_cast<float>(band + 1);
      }
    }
    near.swap(next);
  }
  return mix;
}

// Disparity of the wrong matches, 0 elsewhere. `unmatched`: at each pixel without a right match the share of such pixels that gets a wrong one, 0 = not such a pixel.
// `matches`: the blobs of the last frame, each stays with probability `keep`; becomes those of this frame
std::vector<float> false_matches(const std::vector<float>& unmatched, int width, int height, double size, double max_disparity, double keep, std::vector<FalseMatch>& matches, std::mt19937& rng) {
  std::uniform_real_distribution<double> uniform;
  std::erase_if(matches, [&](const FalseMatch&) { return uniform(rng) >= keep; });
  const double area = std::max(1.0, size * size);
  for (int v = 0; v < height; ++v)
    for (int u = 1; u < width; ++u) {  // the other eye sees nothing left of its column 0: no disparity above u
      const float share = unmatched[static_cast<std::size_t>(v * width + u)];
      if (share > 0.0F && uniform(rng) < share * (1.0 - keep) / area) {
        const double blob = -area * std::log(1.0 - uniform(rng));
        matches.push_back({u, v, blob, uniform(rng) * std::min<double>(u, max_disparity)});
      }
    }
  std::vector<float> out(unmatched.size(), 0.0F);
  for (const auto& m : matches) {
    const double square = m.area / 3.14159265358979323846;
    const int r = static_cast<int>(std::sqrt(square));
    for (int v = std::max(0, m.v - r); v <= std::min(height - 1, m.v + r); ++v)
      for (int u = std::max(0, m.u - r); u <= std::min(width - 1, m.u + r); ++u) {
        const auto i = static_cast<std::size_t>(v * width + u);
        if (unmatched[i] > 0.0F && (u - m.u) * (u - m.u) + (v - m.v) * (v - m.v) <= square) out[i] = static_cast<float>(m.disparity);
      }
  }
  return out;
}

}  // namespace

void set_intrinsics(srf_simulator::render::Camera& camera, const Intrinsics& k) {
  const double sx = camera.width / 640.0, sy = camera.height / 360.0;
  camera.fx = k.fx * sx, camera.fy = k.fy * sy, camera.cx = k.cx * sx, camera.cy = k.cy * sy;
}

DepthModel DepthModel::d435() {
  DepthModel m;
  m.product = "D435";
  m.color = {453.971, 453.901, 325.513, 180.969};
  m.depth = {320.580, 320.580, 318.867, 178.861};
  m.min_z = 0.142, m.max_z = 10.0;
  // Measured on a real hand-held D435 (848x480 decimated by 2, 2026-12-22 recordings; checked on 121005 · 135020 · 151840 · 182236)
  m.depth_sigma = 0.0017, m.noise_range = 2.8;              // 134810 (floor, 0.4–1 m), 181941 · 182236 (floor, 1.3–6 m)
  m.plain_sigma = 0.0095;                                   // 150826 (painted walls, 0.8–6 m); 151840 · 181941 · 182236: up to 15 % more
  m.correlation_width = 21, m.correlation_height = 15;      // 130220 (3.7–7 m)
  m.disparity_step = 1.0 / 32.0;  // 121005: the depth values sit exactly on this grid
  m.edge_band = 3, m.flying_ratio = 0.02;  // 181941 · 182236, edges with a clean near and far side
  m.hole_ratio = 0.007;                    // 181941 · 182236, plain surfaces at 1–6 m
  m.held_ratio = 0.2, m.held_distance = 5.0;  // 181941 · 182236 (painted walls, held still); the distance from 134810
  // 20261223-134922, a hand in front of a still camera (the 8 frames up to 18.68 s 0.017, the next 8 0.025; without the blobs at the edge of the range about a third less): the 848-wide stream loses it below 17 cm (126 px of disparity).
  m.false_ratio = 0.02, m.false_size = 7.0, m.false_held_ratio = 0.4;
  m.false_shadow_ratio = 0.004;  // the shadow beside the same hand at 18–25 cm: 0.003 before 18.1 s, 0.006 after 19.2 s
  return m;
}

DepthModel DepthModel::d405() {
  DepthModel m;
  m.product = "D405";
  constexpr double kPi = 3.14159265358979323846;
  const double fx = 320.0 / std::tan(43.5 * kPi / 180.0), fy = 180.0 / std::tan(29.0 * kPi / 180.0);
  m.color = {fx, fy, 320.0, 180.0};
  m.depth = m.color;  // one sensor for colour and depth
  m.min_z = 0.07, m.max_z = 1.0;
  m.depth_sigma = 0.002;  // the matching noise fields stay 0: no D405 measured
  return m;
}

srf_simulator::render::Camera depth_camera(const DepthModel& model, const srf_simulator::render::Pose& world_from_optical) {
  srf_simulator::render::Camera camera;
  camera.width = model.depth_width;
  camera.height = model.depth_height;
  set_intrinsics(camera, model.depth);
  camera.world_from_optical = world_from_optical;
  return camera;
}

std::vector<std::uint16_t> render_depth(const DepthModel& model, const srf_simulator::render::Camera& camera,
                                        const std::vector<srf_simulator::render::Instance>& instances,
                                        const srf_simulator::render::Lighting& lighting, srf_simulator::render::RenderOptions options,
                                        std::mt19937* rng, HeldNoise* held) {
  options.supersample = 1;
  options.noise = 0.0F;
  options.ids = false;
  options.surface_maps = false;  // the image only decides where matching noise is large, and that was measured without normal maps: they must not change the depth
  srf_simulator::render::Frame frame;
  auto lens = camera;
  lens.cx += 0.5, lens.cy += 0.5;  // the renderer puts pixel centres at +0.5, the calibration (and everyone who reads the image) at whole numbers
  srf_simulator::render::render_camera(lens, instances, lighting, frame, options);
  std::vector<double> raw(frame.depth_mm.begin(), frame.depth_mm.end());
  const double pixel_mm = camera.fx * kStereoBaseline * 1000.0;  // disparity (px) = pixel_mm / depth (mm)
  const double scale = camera.width / 848.0;
  const auto pixels = [scale](int native) { return static_cast<int>(std::lround(native * scale)); };
  const double step = model.disparity_step * scale;
  std::vector<float> noise, mix, texture, unmatched, wrong;
  double flying_above = 0.0, hole_below = 0.0, still = 0.0;  // still: 1 = the image has not moved since the last frame, 0 = far or no last frame
  if (rng != nullptr) {
    if (held != nullptr && held->world_from_optical) {
      const auto moved = held->world_from_optical->inverse() * camera.world_from_optical;
      const double angle = std::acos(std::clamp((moved.r[0][0] + moved.r[1][1] + moved.r[2][2] - 1.0) / 2.0, -1.0, 1.0));
      constexpr double kDistance = 2.5;  // m: the usual depth of a room, turns the camera's shift into image motion
      const double flow = (angle + std::hypot(moved.t.x, moved.t.y, moved.t.z) / kDistance) * camera.fx / scale;
      still = std::exp(-flow / model.held_distance);
    }
    if (held != nullptr) held->world_from_optical = camera.world_from_optical;
    noise = matching_noise(camera.width, camera.height, pixels(model.correlation_width), pixels(model.correlation_height), *rng);
    if (held != nullptr && model.held_ratio > 0.0) {
      auto fresh = matching_noise(camera.width, camera.height, pixels(model.correlation_width), pixels(model.correlation_height), *rng);
      if (held->field.size() == fresh.size()) {
        const double renew = std::sqrt(1.0 - still * still);
        for (std::size_t i = 0; i < fresh.size(); ++i) fresh[i] = static_cast<float>(still * held->field[i] + renew * fresh[i]);
      }
      const double stays = std::sqrt(model.held_ratio), changes = std::sqrt(1.0 - model.held_ratio);
      for (std::size_t i = 0; i < noise.size(); ++i) noise[i] = static_cast<float>(changes * noise[i] + stays * fresh[i]);
      held->field = std::move(fresh);
    }
    if (model.plain_sigma > 0.0) texture = fine_texture(frame.rgb, camera.width, camera.height, std::max(1, pixels(4)), std::max(1, pixels(10)));
    flying_above = normal_tail(model.flying_ratio), hole_below = -normal_tail(model.hole_ratio);
    if (model.edge_band > 0) {  // before the shadow: its near end is an edge too
      std::vector<float> disparity(raw.size());
      for (std::size_t i = 0; i < raw.size(); ++i) disparity[i] = raw[i] > 0.0 ? static_cast<float>(pixel_mm / raw[i]) : 0.0F;
      mix = edge_mix(disparity, camera.width, camera.height, pixels(model.edge_band));
    }
  }
  const bool wrong_matches = rng != nullptr && model.false_size > 0.0 && (model.false_ratio > 0.0 || model.false_shadow_ratio > 0.0);
  std::vector<double> in_reach;  // the scene without what is too near. Its shadow gets fewer wrong matches: the right one wins that place in the other eye
  if (wrong_matches) {
    unmatched.assign(raw.size(), 0.0F);
    for (std::size_t i = 0; i < raw.size(); ++i) {
      if (raw[i] <= 0.0) continue;
      const bool too_near = raw[i] < model.min_z * 1000.0;
      unmatched[i] = static_cast<float>(too_near ? model.false_ratio : model.false_shadow_ratio);
      if (too_near && in_reach.empty()) in_reach = raw;
      if (too_near) in_reach[i] = 0.0;
    }
  }
  if (model.stereo_shadow) realsense_srf::stereo_shadow(raw, camera.width, camera.height, camera.fx);
  if (wrong_matches) {
    if (model.stereo_shadow && !in_reach.empty()) realsense_srf::stereo_shadow(in_reach, camera.width, camera.height, camera.fx);
    for (std::size_t i = 0; i < raw.size(); ++i) {
      if (raw[i] >= model.min_z * 1000.0) unmatched[i] = 0.0F;  // matched
      else if (!in_reach.empty() && in_reach[i] > 0.0) unmatched[i] = static_cast<float>(model.false_ratio);  // in the shadow of something too near
    }
    std::vector<FalseMatch> once;
    wrong = false_matches(unmatched, camera.width, camera.height, model.false_size * scale, pixel_mm / (model.min_z * 1000.0), model.false_held_ratio * still, held != nullptr ? held->false_matches : once, *rng);
  }
  const double sigma = model.depth_sigma * camera.fx * kStereoBaseline, plain = model.plain_sigma * camera.fx * kStereoBaseline;  // px
  const auto in_range = [&model](double mm) { return mm >= model.min_z * 1000.0 && mm <= model.max_z * 1000.0; };
  std::vector<std::uint16_t> out(raw.size(), 0);
  for (std::size_t i = 0; i < raw.size(); ++i) {
    double millimeters = raw[i];
    if (!wrong.empty() && wrong[i] > 0.0F) {
      const double disparity = step > 0.0 ? std::round(wrong[i] / step) * step : wrong[i];
      millimeters = disparity > 0.0 ? pixel_mm / disparity : 0.0;
    } else if (rng != nullptr) {
      double disparity = millimeters > 0.0 ? pixel_mm / millimeters : 0.0;
      if (!mix.empty() && mix[i] > 0.0F) disparity = noise[i] > flying_above ? mix[i] : 0.0;
      if (disparity <= 0.0 || noise[i] < hole_below) continue;
      const double far = model.noise_range > 0.0 ? pixel_mm / disparity / 1000.0 / model.noise_range : 0.0;
      double textured = sigma * (1.0 + far * far);
      if (plain > 0.0) textured = std::min(textured, plain);
      disparity += noise[i] * (texture.empty() ? textured : std::lerp(plain, textured, static_cast<double>(texture[i])));
      if (step > 0.0) disparity = std::round(disparity / step) * step;
      millimeters = disparity > 0.0 ? pixel_mm / disparity : 0.0;
    }
    if (in_range(millimeters)) out[i] = static_cast<std::uint16_t>(std::lround(millimeters));
  }
  return out;
}

}  // namespace realsense_srf::simulator

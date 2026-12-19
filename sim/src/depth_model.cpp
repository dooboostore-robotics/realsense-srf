#include "realsense_srf/sim/depth_model.hpp"

#include <algorithm>
#include <cmath>

#include "realsense_srf/align_depth.hpp"
#include "srf_simulator/render/gpu_renderer.hpp"

namespace realsense_srf::sim {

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
  m.depth_sigma = 0.005;  // 5 mm at 1 m, 0.5 mm at 30 cm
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
  m.depth_sigma = 0.002;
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
                                        std::mt19937* rng) {
  options.supersample = 1;
  options.noise = 0.0F;
  options.ids = false;
  srf_simulator::render::Frame frame;
  srf_simulator::render::render_camera(camera, instances, lighting, frame, options);
  std::vector<double> raw(frame.depth_mm.begin(), frame.depth_mm.end());
  if (model.stereo_shadow) realsense_srf::stereo_shadow(raw, camera.width, camera.height, camera.fx);
  std::normal_distribution<double> normal(0.0, 1.0);
  std::vector<std::uint16_t> out(raw.size());
  for (std::size_t i = 0; i < raw.size(); ++i) {
    double millimeters = raw[i];
    if (millimeters < model.min_z * 1000.0 || millimeters > model.max_z * 1000.0) millimeters = 0.0;
    if (millimeters > 0.0 && rng != nullptr) {
      const double z = millimeters / 1000.0;
      millimeters = std::clamp(millimeters + normal(*rng) * model.depth_sigma * z * z * 1000.0, 1.0, 65535.0);
    }
    out[i] = static_cast<std::uint16_t>(millimeters);
  }
  return out;
}

}  // namespace realsense_srf::sim

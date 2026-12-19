#pragma once
// Simulated RealSense models: colour / depth intrinsics, depth range and noise of a real device, and the depth rendering
// that applies them (min/max Z → 0, stereo shadow, Gaussian noise that grows with distance²).
#include <cstdint>
#include <random>
#include <string>
#include <vector>

#include "srf_simulator/render/scene_renderer.hpp"

namespace realsense_srf::sim {

struct Intrinsics {  // pixels, written for 640x360 and scaled to the camera size
  double fx, fy, cx, cy;
};
void set_intrinsics(srf_simulator::render::Camera& camera, const Intrinsics& k640x360);

struct DepthModel {
  std::string product;  // "D435", "D405"
  Intrinsics color, depth;
  int depth_width = 640, depth_height = 360;
  double min_z = 0.1, max_z = 10.0;  // m, outside → 0 (no value)
  double depth_sigma = 0.005;        // m at 1 m (stereo error grows with z²)
  bool stereo_shadow = true;         // occlusion shadow next to edges, like the real stereo pair

  // D435: factory calibration of a real unit (serial 261822074109) at 640x360, Min-Z 14.2 cm (measured 0.1 percentile).
  //   colour 70.4° × 43.3°, depth (left IR) 89.9° × 58.6°.
  static DepthModel d435();
  // D405 (close-range wrist camera): datasheet 87° × 58°, best at 7–50 cm. Not a measured calibration.
  static DepthModel d405();
};

srf_simulator::render::Camera depth_camera(const DepthModel& model, const srf_simulator::render::Pose& world_from_optical);

// Depth only (no supersampling or pixel noise) → 16-bit mm (0 = none). With rng, Gaussian noise σ = model.depth_sigma · z².
std::vector<std::uint16_t> render_depth(const DepthModel& model, const srf_simulator::render::Camera& camera,
                                        const std::vector<srf_simulator::render::Instance>& instances,
                                        const srf_simulator::render::Lighting& lighting, srf_simulator::render::RenderOptions options,
                                        std::mt19937* rng);

}  // namespace realsense_srf::sim

#pragma once
// Simulated RealSense models: colour / depth intrinsics, depth range and noise of a real device, and the depth rendering
// that applies them: min/max Z → 0, stereo shadow, and matching noise added to the disparity (so depth error grows with
// distance²) that is smooth across neighbouring pixels — averaging nearby points does not remove it.
#include <cstdint>
#include <optional>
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
  double noise_range = 0.0;          // m: beyond the z² law the error also grows by 1 + (z / noise_range)² (far texture is too fine to match), up to plain_sigma. 0 = not
  double plain_sigma = 0.0;          // m at 1 m: σ on surfaces without fine texture (painted walls), z² only. 0 = depth_sigma everywhere
  bool stereo_shadow = true;         // occlusion shadow next to edges, like the real stereo pair
  // Stereo matching noise, in pixels of the 848-wide stream (scaled to depth_width). 0 = without that effect
  int correlation_width = 0, correlation_height = 0;  // matching window: the noise's autocorrelation falls linearly to 0 at this distance
  double disparity_step = 0.0;                        // sub-pixel resolution of the disparity
  int edge_band = 0;                                  // width of the unmatched band on the far side of a depth edge
  double flying_ratio = 0.0;                          // share of that band that gets a depth between the two sides instead of none (flying pixels)
  double held_ratio = 0.0;                            // share of the noise variance that stays from frame to frame while the image does not move
  double held_distance = 1.0;                         // image motion after which that part has changed (falls to 1/e)
  double hole_ratio = 0.0;                            // share of pixels without a match, in blobs of the matching window
  double false_ratio = 0.0;                           // share of a surface nearer than min_z, and of its stereo shadow, that gets a wrong match: small blobs, each at one random depth from min_z to far
  double false_shadow_ratio = 0.0;                    // the same in the stereo shadow of everything else
  double false_size = 0.0;                            // side of the square with the mean area of those blobs (the areas are spread exponentially)
  double false_held_ratio = 0.0;                      // share of those blobs that stays from frame to frame while the image does not move (held_distance)

  // D435: factory calibration of a real unit (serial 261822074109) at 640x360, Min-Z 14.2 cm (measured 0.1 percentile).
  //   colour 70.4° × 43.3°, depth (left IR) 89.9° × 58.6°.
  static DepthModel d435();
  // D405 (close-range wrist camera): datasheet 87° × 58°, best at 7–50 cm. Not a measured calibration.
  static DepthModel d405();
};

struct FalseMatch {  // one blob of false_ratio: a disc in the image, all at one disparity
  int u, v;
  double area, disparity;  // px²; px
};

// What one camera keeps between frames for held_ratio and false_held_ratio
struct HeldNoise {
  std::vector<float> field;
  std::vector<FalseMatch> false_matches;
  std::optional<srf_simulator::render::Pose> world_from_optical;  // of the last frame
};

srf_simulator::render::Camera depth_camera(const DepthModel& model, const srf_simulator::render::Pose& world_from_optical);

// Depth only (no supersampling or colour noise) → 16-bit mm (0 = none). With rng, the model's noise (σ = depth_sigma · z², plain_sigma · z² where the image shows no fine texture), disparity steps, edge band, holes and false matches. With held, part of the noise stays between calls.
std::vector<std::uint16_t> render_depth(const DepthModel& model, const srf_simulator::render::Camera& camera,
                                        const std::vector<srf_simulator::render::Instance>& instances,
                                        const srf_simulator::render::Lighting& lighting, srf_simulator::render::RenderOptions options,
                                        std::mt19937* rng, HeldNoise* held = nullptr);

}  // namespace realsense_srf::sim

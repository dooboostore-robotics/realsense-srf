#pragma once
// Depth post-processing for a depth camera on a robot: the usual problems of a wrist or body depth camera, solved once.
//
//   raw depth ─► mask (pixels the robot sees of itself, e.g. its gripper) ─► range limit
//             ─► floor plane fit (correct the camera pose from the floor it sees) ─► drop points inside the robot's body box
//             ─► fill small gaps (join fragmented depth inside one object) ─► align to the color image
//
// Pure functions: no node, no threads. DepthProcessorNode runs them on live topics.
#include <array>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <vector>

#include "realsense_srf/align_depth.hpp"
#include "srf_engine/msgs.hpp"

namespace realsense_srf {

// Polygon in depth-image coordinates scaled to 0..1000 (resolution independent), even-odd rule.
using Polygon = std::vector<std::array<double, 2>>;

// Box in the base frame: points with x_min < x < x_max and |y| < y_abs are the robot's own body. Disabled when x_max <= x_min.
struct BodyBox {
  double x_min = 0.0, x_max = 0.0, y_abs = 0.0;
  [[nodiscard]] bool enabled() const { return x_max > x_min; }
};

// Fill runs of empty pixels (0) up to max_gap_px long, horizontally then vertically, when the depths on both ends
// differ by at most max_diff_mm (linear interpolation). Joins depth broken up inside one object (transparent plastic,
// glare) but keeps the jump between an object and the floor behind it.
struct DepthFill {
  bool enabled = false;
  int max_gap_px = 4;
  double max_diff_mm = 30.0;
};

struct DepthProcessingOptions {
  std::vector<Polygon> mask;   // pixels to drop (depth image)
  double max_range_m = 3.0;    // drop depth beyond this; <= 0 keeps everything
  bool floor_fit = false;      // fit the floor plane and correct the camera pose
  double floor_z = -0.01;      // floor height in the base frame (m)
  BodyBox body;                // drop points inside the robot's body
  DepthFill fill;
};

// One depth frame and where the camera was. Intrinsics in pixels; transforms take optical-frame points to the base frame.
struct DepthInput {
  std::vector<std::uint16_t> depth_mm;  // depth.width x depth.height, 0 = no depth
  CameraIntrinsics depth, color;
  srf_engine::msgs::Transform base_from_depth;
  srf_engine::msgs::Transform base_from_color;
};

struct ProcessedDepth {
  std::vector<std::uint16_t> mm;   // aligned to color: color.width x color.height, mm, 0 = no depth
  int width = 0, height = 0;
  srf_engine::msgs::Transform base_from_color;  // corrected color camera pose (the input pose when the floor fit is off or fails)
  bool fitted = false;                   // floor fit applied
  double angle_deg = 0.0, dz_m = 0.0;    // correction applied
  std::size_t filled = 0;                // pixels filled (depth image)
};

// Polygons (0..1000 image coordinates, even-odd) → width x height, 1 where a pixel center is inside.
std::vector<std::uint8_t> mask_image(int width, int height, const std::vector<Polygon>& mask);

// Pinhole intrinsics from fields of view (principal point at the image center); vfov_deg <= 0 → fy = fx.
CameraIntrinsics pinhole(int width, int height, double hfov_deg, double vfov_deg);
// The same lens for an image of another size (decimated depth, resized colour)
CameraIntrinsics scaled(const CameraIntrinsics& k, int width, int height);

// 16UC1 Image → width x height mm values (row-major). Empty when the image is not 16UC1 or too short.
std::vector<std::uint16_t> depth_mm_of(const srf_engine::msgs::Image& image);

// color_from_depth as a TF transform (a depth optical-frame point → color optical frame) → CameraExtrinsics.
CameraExtrinsics extrinsics_of(const srf_engine::msgs::Transform& color_from_depth);

// Number of pixels filled. mm is width x height, row-major.
std::size_t fill_depth_gaps(std::vector<std::uint16_t>& mm, int width, int height, int max_gap, double max_diff_mm);

// RANSAC plane over depth points within ±6 cm of the expected floor, refined by least squares; returns base_from_optical
// corrected so that plane sits at z = floor_z. nullopt when there are too few floor points (200, or under half on the plane)
// or the correction exceeds 5° or 4 cm (then the model pose is likely right and the "floor" is something else).
std::optional<srf_engine::msgs::Transform> fit_floor(const std::vector<std::uint16_t>& depth_mm, const CameraIntrinsics& depth,
                                              const srf_engine::msgs::Transform& base_from_optical, double floor_z, const BodyBox& body = {});

// The whole pipeline. nullopt when the input is unusable (size mismatch, zero intrinsics).
std::optional<ProcessedDepth> process_depth(DepthInput input, const DepthProcessingOptions& options);

}  // namespace realsense_srf

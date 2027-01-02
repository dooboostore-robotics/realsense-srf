// Depth noise of the simulated RealSense, measured on a flat wall seen straight on
#include "realsense_srf/simulator/depth_model.hpp"

#include <array>
#include <chrono>
#include <cmath>
#include <cstring>
#include <optional>
#include <random>
#include <thread>
#include <vector>

#include "realsense_srf/align_depth.hpp"
#include "realsense_srf/point_cloud.hpp"
#include "realsense_srf/simulator/hardware/simulated_realsense_hardware.hpp"
#include "test_framework.hpp"

namespace srender = srf_simulator::render;
using realsense_srf::simulator::DepthModel;

namespace {

srender::Instance box(double width, double depth, double x, double z) {
  srender::Instance instance;
  instance.mesh = srender::make_box(width, width, depth);
  instance.pose = srender::Pose::translation(x, 0.0, z);
  return instance;
}
std::vector<srender::Instance> wall(double z) { return {box(60.0, 0.1, 0.0, z + 0.05)}; }

// The same wall with a checkerboard of `pixels`-wide squares in the image
std::vector<srender::Instance> textured_wall(const DepthModel& model, double z, double pixels) {
  auto texture = std::make_shared<srender::Texture>();
  texture->width = texture->height = 2;
  for (const int grey : {90, 170, 170, 90}) texture->rgba.insert(texture->rgba.end(), {static_cast<std::uint8_t>(grey), static_cast<std::uint8_t>(grey), static_cast<std::uint8_t>(grey), 255});
  srender::Instance instance;
  instance.mesh = srender::make_quad(20.0, 20.0);
  instance.pose = srender::Pose::rpy({0.0, 0.0, z}, {3.14159265358979323846, 0.0, 0.0});  // faces the camera
  instance.material.texture = texture;
  const auto repeats = static_cast<float>(20.0 * model.depth.fx / z / (2.0 * pixels));
  instance.material.uv_scale = {repeats, repeats};
  return {instance};
}

std::vector<std::uint16_t> shoot(const DepthModel& model, const std::vector<srender::Instance>& scene, std::mt19937* rng) {
  return realsense_srf::simulator::render_depth(model, realsense_srf::simulator::depth_camera(model, {}), scene, {}, {}, rng);
}

// Disparity error (px) of the valid wall pixels, 0 where there is no depth; rows of model.depth_width
struct Error {
  std::vector<double> px;
  std::vector<bool> valid;
  double sigma = 0.0;
};
Error wall_error(DepthModel model, const std::vector<srender::Instance>& scene, std::mt19937& rng) {
  model.false_ratio = model.false_shadow_ratio = 0.0;  // the band at the left edge the other eye does not see: not noise of the wall
  const double f = model.depth.fx * realsense_srf::kStereoBaseline * 1000.0;
  const auto depth = shoot(model, scene, &rng);
  Error e{std::vector<double>(depth.size(), 0.0), std::vector<bool>(depth.size(), false)};
  double mean = 0.0, square = 0.0;
  int n = 0;
  for (std::size_t i = 0; i < depth.size(); ++i) {
    if (depth[i] == 0) continue;
    e.px[i] = f / depth[i], e.valid[i] = true;
    mean += e.px[i], ++n;
  }
  mean /= n;
  for (std::size_t i = 0; i < depth.size(); ++i) {
    if (e.valid[i]) e.px[i] -= mean, square += e.px[i] * e.px[i];
  }
  e.sigma = std::sqrt(square / n);
  return e;
}

double correlation(const Error& e, int width, std::size_t lag_u, std::size_t lag_v) {
  double sum = 0.0;
  int n = 0;
  const std::size_t shift = lag_v * static_cast<std::size_t>(width) + lag_u;
  for (std::size_t i = 0; i + shift < e.px.size(); ++i) {
    if (i % static_cast<std::size_t>(width) + lag_u >= static_cast<std::size_t>(width) || !e.valid[i] || !e.valid[i + shift]) continue;
    sum += e.px[i] * e.px[i + shift], ++n;
  }
  return sum / n / (e.sigma * e.sigma);
}

struct Mount final : srf_simulator::mounts::CameraMount {
  std::function<void(double)> callback;
  srf_engine::msgs::Pose2D pose;
  std::array<double, 2> tilt{};
  void set_camera_callback(const void*, std::function<void(double)> f) override { callback = std::move(f); }
  srf_engine::msgs::Pose2D base_pose() const override { return pose; }
  std::array<double, 2> base_tilt() const override { return tilt; }
  std::map<std::string, double> joint_positions() const override { return {}; }
};

}  // namespace

SRF_TEST(depth_noise_sigma_grows_with_distance_squared_and_is_larger_on_plain_surfaces) {
  const DepthModel model = DepthModel::d435();
  std::mt19937 rng(42);
  for (const double z : {1.0, 2.0, 3.0}) {
    const auto sigma_m = [&](const std::vector<srender::Instance>& scene) { return wall_error(model, scene, rng).sigma * z * z / (model.depth.fx * realsense_srf::kStereoBaseline); };
    const double plain = model.plain_sigma * z * z, textured = std::min(plain, model.depth_sigma * z * z * (1.0 + std::pow(z / model.noise_range, 2)));
    CHECK_NEAR(textured, sigma_m(textured_wall(model, z, 4.0)), 0.08 * textured);
    CHECK_NEAR(plain, sigma_m(wall(z)), 0.08 * plain);
  }
}

SRF_TEST(depth_noise_autocorrelation_falls_linearly_over_the_matching_window) {
  const DepthModel model = DepthModel::d435();
  std::mt19937 rng(42);
  const Error e = wall_error(model, wall(2.0), rng);
  const auto pixels = [&](int native) { return static_cast<std::size_t>(std::lround(native * model.depth_width / 848.0)); };
  const auto w = pixels(model.correlation_width), h = pixels(model.correlation_height);
  CHECK_NEAR(1.0 - 1.0 / static_cast<double>(w), correlation(e, model.depth_width, 1, 0), 0.05);
  CHECK_NEAR(0.5, correlation(e, model.depth_width, w / 2, 0), 0.08);
  CHECK_NEAR(0.0, correlation(e, model.depth_width, w + 2, 0), 0.08);
  CHECK_NEAR(0.5, correlation(e, model.depth_width, 0, h / 2), 0.08);
  CHECK_NEAR(0.0, correlation(e, model.depth_width, 0, h + 2), 0.08);
}

SRF_TEST(depth_noise_all_zero_is_the_rendered_depth_and_the_seed_repeats) {
  auto scene = wall(2.0);
  scene.push_back(box(0.4, 0.4, 0.1, 1.0));
  DepthModel clean = DepthModel::d435();
  clean.depth_sigma = clean.plain_sigma = clean.disparity_step = clean.flying_ratio = clean.hole_ratio = clean.held_ratio = clean.false_ratio = clean.false_shadow_ratio = 0.0;
  clean.correlation_width = clean.correlation_height = clean.edge_band = 0;
  std::mt19937 rng(42), a(7), b(7), c(8);
  CHECK(shoot(clean, scene, &rng) == shoot(DepthModel::d435(), scene, nullptr));
  const auto first = shoot(DepthModel::d435(), scene, &a);
  CHECK(first == shoot(DepthModel::d435(), scene, &b));
  CHECK(first != shoot(DepthModel::d435(), scene, &c));
}

// The noise looks at the image texture (plain_sigma): normal and roughness maps must not reach it
SRF_TEST(surface_maps_leave_the_noisy_depth_alone) {
  const auto model = DepthModel::d435();
  const auto shot = [&](bool maps) {
    auto scene = textured_wall(model, 1.5, 3.0);
    auto& material = scene[0].material;
    if (maps) {
      auto normals = std::make_shared<srender::Texture>(*material.texture);  // slopes left and right
      for (std::size_t i = 0; i < normals->rgba.size(); i += 4) normals->rgba[i] = i % 8 == 0 ? 40 : 215, normals->rgba[i + 1] = 128, normals->rgba[i + 2] = 200;
      material.normal_map = normals;
      material.roughness = 0.0F;
    }
    material.texture = nullptr;
    std::mt19937 rng(5);
    return shoot(model, scene, &rng);
  };
  CHECK(shot(true) == shot(false));
}

SRF_TEST(part_of_the_noise_stays_while_the_camera_is_still) {
  const DepthModel model = DepthModel::d435();
  const auto scene = wall(2.0);
  std::mt19937 rng(42);
  realsense_srf::simulator::HeldNoise held;
  const auto shot = [&](double yaw) {
    const auto depth = realsense_srf::simulator::render_depth(model, realsense_srf::simulator::depth_camera(model, srender::Pose::axis_angle({0.0, 1.0, 0.0}, yaw)), scene, {}, {}, &rng, &held);
    std::vector<double> error;
    for (int v = 100; v < 260; ++v)
      for (int u = 200; u < 440; ++u) {
        const auto mm = depth[static_cast<std::size_t>(v * model.depth_width + u)];
        error.push_back(mm == 0 ? 0.0 : 1.0 / mm - (std::cos(yaw) + (u - model.depth.cx) / model.depth.fx * -std::sin(yaw)) / 2000.0);
      }
    return error;
  };
  const auto share = [](const std::vector<double>& a, const std::vector<double>& b) {
    double ab = 0.0, aa = 0.0, bb = 0.0;
    for (std::size_t i = 0; i < a.size(); ++i) ab += a[i] * b[i], aa += a[i] * a[i], bb += b[i] * b[i];
    return ab / std::sqrt(aa * bb);
  };
  double still = 0.0, moved = 0.0;
  for (int i = 0; i < 20; ++i) {
    const auto first = shot(0.0), second = shot(0.0), third = shot(0.1);  // 0.1 rad = 42 px of the 848-wide stream
    still += share(first, second) / 20.0, moved += share(second, third) / 20.0;
  }
  CHECK_NEAR(model.held_ratio, still, 0.08);
  CHECK_NEAR(0.0, moved, 0.08);
}

SRF_TEST(depth_edges_have_a_band_of_holes_and_flying_pixels) {
  auto scene = wall(2.0);
  scene.push_back(box(0.4, 0.4, 0.0, 1.0));  // front face at 0.8 m, right edge at u = 319 + 80
  DepthModel model = DepthModel::d435();
  model.hole_ratio = 0.0;
  const int band = static_cast<int>(std::lround(model.edge_band * model.depth_width / 848.0));
  std::mt19937 rng(42);
  int holes = 0, flying = 0, total = 0;
  for (int frame = 0; frame < 20; ++frame) {
    const auto depth = shoot(model, scene, &rng);
    for (int v = 140; v < 220; ++v) {
      const auto* row = depth.data() + v * model.depth_width;
      int edge = 380;
      while (edge < 420 && row[edge] > 0 && row[edge] < 900) ++edge;
      for (int u = edge; u < edge + band; ++u) holes += row[u] == 0, flying += row[u] > 900 && row[u] < 1800, ++total;
      CHECK(row[edge + band] > 1800);
    }
  }
  CHECK_EQ(total, holes + flying);
  CHECK_NEAR(model.flying_ratio, static_cast<double>(flying) / total, 0.05);
}

SRF_TEST(surfaces_too_near_to_match_get_blobs_of_wrong_depth) {
  const DepthModel model = DepthModel::d435();
  const auto scene = wall(0.1);  // nearer than min_z everywhere
  const double limit = model.depth.fx * realsense_srf::kStereoBaseline / model.min_z;  // px
  std::mt19937 rng(42);
  int wrong = 0, total = 0, starts = 0;
  double disparity = 0.0;
  for (int frame = 0; frame < 40; ++frame) {
    const auto depth = shoot(model, scene, &rng);
    for (int v = 0; v < model.depth_height; ++v)
      for (int u = static_cast<int>(limit) + 1; u < model.depth_width; ++u) {  // further left the other eye's image ends before the limit
        const auto i = static_cast<std::size_t>(v * model.depth_width + u);
        ++total;
        if (depth[i] == 0) continue;
        CHECK(depth[i] >= model.min_z * 1000.0 && depth[i] <= model.max_z * 1000.0);
        ++wrong, starts += depth[i - 1] != depth[i];
        disparity += model.depth.fx * realsense_srf::kStereoBaseline * 1000.0 / depth[i];
      }
  }
  CHECK_NEAR(model.false_ratio, static_cast<double>(wrong) / total, 0.15 * model.false_ratio);
  CHECK_NEAR(0.5 * limit, disparity / wrong, 0.1 * limit);  // from near to far alike
  CHECK(wrong > 3 * starts);                                // blobs at one depth, not single pixels
  DepthModel off = model;
  off.false_ratio = 0.0;
  for (const auto mm : shoot(off, scene, &rng)) CHECK_EQ(0, static_cast<int>(mm));
}

SRF_TEST(wrong_matches_in_the_shadow_are_rare_unless_its_cause_is_too_near) {
  const DepthModel model = DepthModel::d435();
  std::mt19937 rng(42);
  const auto share = [&](double z) {  // of the shadow left of a box whose front face is at z, 2 m before the wall
    auto scene = wall(z + 2.0);
    scene.push_back(box(2.0, 0.02, 1.0, z + 0.01));  // from the middle of the image to the right
    const int edge = static_cast<int>(model.depth.cx), width = static_cast<int>(model.depth.fx * realsense_srf::kStereoBaseline * (1.0 / z - 1.0 / (z + 2.0)));
    int wrong = 0, total = 0;
    for (int frame = 0; frame < 60; ++frame) {
      const auto depth = shoot(model, scene, &rng);
      for (int v = 0; v < model.depth_height; ++v)
        for (int u = edge - width + 8; u < edge - 8; ++u) wrong += depth[static_cast<std::size_t>(v * model.depth_width + u)] != 0, ++total;
    }
    return static_cast<double>(wrong) / total;
  };
  CHECK_NEAR(model.false_shadow_ratio, share(0.2), 0.3 * model.false_shadow_ratio);
  CHECK_NEAR(model.false_ratio, share(0.13), 0.3 * model.false_ratio);
}

SRF_TEST(part_of_the_wrong_matches_stays_while_the_camera_is_still) {
  const DepthModel model = DepthModel::d435();
  const auto scene = wall(0.1);
  std::mt19937 rng(42);
  realsense_srf::simulator::HeldNoise held;
  const auto shot = [&](double x) { return realsense_srf::simulator::render_depth(model, realsense_srf::simulator::depth_camera(model, srender::Pose::translation(x, 0.0, 0.0)), scene, {}, {}, &rng, &held); };
  int both_still = 0, both_moved = 0, still = 0, moved = 0;
  constexpr int kRounds = 40;
  for (int i = 0; i < kRounds; ++i) {
    const auto first = shot(0.0), second = shot(0.0), third = shot(0.3);  // 0.3 m = 51 px of the 848-wide stream
    for (std::size_t p = 0; p < first.size(); ++p) still += first[p] != 0, moved += second[p] != 0, both_still += first[p] != 0 && first[p] == second[p], both_moved += second[p] != 0 && second[p] == third[p];
  }
  CHECK_NEAR(model.false_held_ratio, static_cast<double>(both_still) / still, 0.08);
  CHECK_NEAR(0.0, static_cast<double>(both_moved) / moved, 0.02);
  CHECK_NEAR(model.false_ratio, static_cast<double>(moved) / (kRounds * model.depth_width * model.depth_height), 0.15 * model.false_ratio);  // the staying ones do not add up
}

SRF_TEST(mount_error_and_body_tilt_move_the_rendered_camera) {
  struct Scene final : srender::SceneSource {
    void add_render_instances(std::vector<srender::Instance>& out, bool) const override { out.push_back(box(1.0, 0.1, 0.0, 2.05)); }
  };
  const auto depth = [](std::uint32_t seed, double meters, double degrees, srf_engine::msgs::Pose2D pose = {}, double roll = 0.0) {
    realsense_srf::simulator::SimulatedRealSenseOptions options;
    options.urdf_text = "<robot name=\"r\"><link name=\"camera\"/></robot>";
    options.color_link = options.depth_link = "camera";
    options.noisy = false;
    options.seed = seed;
    options.mount_error_m = meters, options.mount_error_deg = degrees;
    Mount mount;
    mount.pose = pose, mount.tilt = {roll, 0.0};
    const Scene scene;
    realsense_srf::simulator::SimulatedRealSenseHardware camera(options);
    camera.attach(mount, &scene);
    camera.start();
    mount.callback(0.0);
    for (int i = 0; i < 1000; ++i) {
      if (const auto image = camera.take_depth()) return image->data;
      std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    return std::vector<std::uint8_t>{};
  };
  const auto exact = depth(1, 0.0, 0.0), moved = depth(1, 0.003, 0.5);
  CHECK(!exact.empty());
  CHECK(exact == depth(2, 0.0, 0.0));
  CHECK(exact != moved);
  CHECK(moved == depth(1, 0.003, 0.5));
  CHECK(moved != depth(2, 0.003, 0.5));
  // A tilted body turns about itself: the centre ray (up, to the face at 2 m) gets longer by 1 / cos wherever the body stands
  const auto tilted = depth(1, 0.0, 0.0, {0.1, 0.0, 0.7}, 0.2);
  const DepthModel model = DepthModel::d435();
  const auto centre = 2 * static_cast<std::size_t>(std::lround(model.depth.cy) * model.depth_width + std::lround(model.depth.cx));
  CHECK(!tilted.empty());
  CHECK_NEAR(2000.0 / std::cos(0.2), tilted[centre] + 256.0 * tilted[centre + 1], 4.0);
}

SRF_TEST(calibration_puts_the_colour_on_the_shape) {  // the D435's colour lens centre is 5 px beside the image centre: an ideal pinhole colours 2.4 cm beside at 2 m
  struct Scene final : srender::SceneSource {
    void add_render_instances(std::vector<srender::Instance>& out, bool) const override {
      for (const double side : {-1.0, 1.0}) {
        out.push_back(box(2.0, 0.1, side, 2.05));
        out.back().material.color = side < 0.0 ? srender::Color{0.02F, 0.02F, 0.02F} : srender::Color{1.0F, 1.0F, 1.0F};
      }
    }
  };
  realsense_srf::simulator::SimulatedRealSenseOptions options;
  options.urdf_text = "<robot name=\"r\"><link name=\"camera\"/></robot>";
  options.color_link = options.depth_link = "camera";
  options.noisy = false;
  Mount mount;
  const Scene scene;
  realsense_srf::simulator::SimulatedRealSenseHardware camera(options);
  camera.attach(mount, &scene);
  camera.start();
  mount.callback(0.0);
  std::optional<realsense_srf::RealSenseImage> depth;
  for (int i = 0; i < 1000 && !(depth = camera.snapshot_depth()); ++i) std::this_thread::sleep_for(std::chrono::milliseconds(10));
  const auto color = camera.snapshot_color();
  const auto unit = camera.calibration();
  CHECK(depth.has_value() && color.has_value() && unit.has_value());
  if (!depth || !color || !unit) return;
  std::vector<std::uint16_t> mm(depth->data.size() / 2);
  std::memcpy(mm.data(), depth->data.data(), depth->data.size());
  const auto cloud = realsense_srf::make_point_cloud(mm, unit->depth, color->data, unit->color, unit->color_from_depth);
  int near_edge = 0, wrong = 0;
  for (std::size_t i = 0; i < cloud.width; ++i) {
    float x = 0.0F;
    std::memcpy(&x, cloud.data.data() + i * 16, 4);
    if (std::abs(x) < 0.008 || std::abs(x) > 0.024) continue;
    ++near_edge, wrong += (cloud.data[i * 16 + 13] > 100) != (x > 0.0F);
  }
  CHECK(near_edge > 500);
  CHECK(wrong < near_edge / 20);
}

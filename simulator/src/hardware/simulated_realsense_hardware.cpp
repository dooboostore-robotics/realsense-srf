#include "realsense_srf/simulator/hardware/simulated_realsense_hardware.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <utility>

#include "realsense_srf/frame_encode.hpp"
#include "srf_simulator/render/gpu_renderer.hpp"

namespace realsense_srf::simulator {

namespace srender = srf_simulator::render;
using Clock = std::chrono::steady_clock;

SimulatedRealSenseHardware::SimulatedRealSenseHardware(SimulatedRealSenseOptions options)
    : srf_simulator::SimPlugin({"realsense_srf." + options.model.product, "RealSense " + options.model.product + " (sim)", "1.0", {"CameraMount"}}),
      options_(std::move(options)),
      robot_mesh_(options_.urdf_text.empty() ? std::make_unique<srender::RobotMesh>(options_.urdf_path)
                                             : std::make_unique<srender::RobotMesh>(options_.urdf_text, options_.urdf_dir)),
      rng_(options_.seed) {
  options_.width = std::max<std::uint32_t>(32, options_.width);
  options_.height = std::max<std::uint32_t>(24, options_.height);
  for (const auto& link : options_.hidden_links) robot_mesh_->hide_link(link);
  {
    srender::Camera color;
    color.width = static_cast<int>(options_.width), color.height = static_cast<int>(options_.height);
    set_intrinsics(color, options_.model.color);
    const auto depth = depth_camera(options_.model, {});
    const auto color_from_depth = robot_mesh_->link_pose(options_.color_link, {}, {}).inverse() * robot_mesh_->link_pose(options_.depth_link, {}, {});
    calibration_ = {{depth.width, depth.height, depth.fx, depth.fy, depth.cx, depth.cy}, {color.width, color.height, color.fx, color.fy, color.cx, color.cy}, {}};
    for (int i = 0; i < 9; ++i) calibration_.color_from_depth.r[i] = color_from_depth.r[static_cast<std::size_t>(i / 3)][static_cast<std::size_t>(i % 3)];
    calibration_.color_from_depth.t[0] = color_from_depth.t.x, calibration_.color_from_depth.t[1] = color_from_depth.t.y, calibration_.color_from_depth.t[2] = color_from_depth.t.z;
  }
  if (options_.mount_error_m > 0.0 || options_.mount_error_deg > 0.0) {
    std::normal_distribution<double> normal;
    const auto axes = [&](double sigma) { return std::array<double, 3>{normal(rng_) * sigma, normal(rng_) * sigma, normal(rng_) * sigma}; };
    const auto xyz = axes(options_.mount_error_m);
    mount_ = srender::Pose::rpy(xyz, axes(options_.mount_error_deg * 3.14159265358979323846 / 180.0));
  }
}

SimulatedRealSenseHardware::~SimulatedRealSenseHardware() {
  stop();
  detach();
}

void SimulatedRealSenseHardware::initialize(srf_simulator::SimHost& host, srf_simulator::RobotSlot& robot) {
  robot_ = &robot;
  auto* mount = robot.mount<srf_simulator::mounts::CameraMount>();
  if (mount == nullptr) {
    std::fprintf(stderr, "[realsense_srf::simulator] the robot has no CameraMount — the camera stays dark\n");
    return;
  }
  attach(*mount, host.world_as<srender::SceneSource>(), &host.world());
}

void SimulatedRealSenseHardware::shutdown() {
  stop();
  detach();
}

void SimulatedRealSenseHardware::attach(srf_simulator::mounts::CameraMount& camera, const srender::SceneSource* scene, const srf_simulator::World* world) {
  camera_mount_ = &camera;
  scene_ = scene;
  world_ = world;
  camera.set_camera_callback(this, [this](double time) { render(time); });
}

void SimulatedRealSenseHardware::detach() {
  if (camera_mount_ != nullptr) camera_mount_->set_camera_callback(this, {});
  camera_mount_ = nullptr;
}

void SimulatedRealSenseHardware::start() {
  if (running_.exchange(true)) return;
  if (!worker_.joinable()) worker_ = std::thread([this] { worker_loop(); });
}

void SimulatedRealSenseHardware::stop() {
  running_.store(false);
  {
    std::lock_guard<std::mutex> lock(job_mutex_);
    worker_stop_ = true;
    job_.reset();
  }
  job_cv_.notify_all();
  if (worker_.joinable()) worker_.join();
  worker_stop_ = false;
}

void SimulatedRealSenseHardware::render(double time) {
  if (!running_.load() || camera_mount_ == nullptr) return;
  instances_.clear();
  if (scene_ != nullptr) {
    scene_->add_render_instances(instances_);
  } else if (world_ != nullptr) {  // plain world: srf-simulator basic scene (walls, a floor, each object from its reported visuals; robots are drawn from the URDF below)
    srender::add_basic_world_instances(*world_, instances_);
  }
  const auto base = camera_mount_->base_pose();
  const auto joints = camera_mount_->joint_positions();
  // Bodies off the floor (drone, hand-held): base_footprint above the floor and tilted about itself
  const auto [roll, pitch] = camera_mount_->base_tilt();
  const srender::Pose level = srender::Pose::rpy({base.x, base.y, 0.0}, {0.0, 0.0, base.theta});
  const srender::Pose lift = srender::Pose::translation(0.0, 0.0, camera_mount_->base_height()) * level * srender::Pose::rpy({0.0, 0.0, 0.0}, {roll, pitch, 0.0}) * level.inverse();
  const std::size_t robot_begin = instances_.size();
  robot_mesh_->add_instances(base, joints, instances_);
  for (std::size_t i = robot_begin; i < instances_.size(); ++i) instances_[i].pose = lift * instances_[i].pose;

  Job job;
  job.camera.width = static_cast<int>(options_.width);
  job.camera.height = static_cast<int>(options_.height);
  set_intrinsics(job.camera, options_.model.color);
  const srender::Pose color_pose = lift * robot_mesh_->link_pose(options_.color_link, base, joints);
  job.camera.world_from_optical = color_pose * mount_;
  job.depth_camera = depth_camera(options_.model, job.camera.world_from_optical * color_pose.inverse() * lift * robot_mesh_->link_pose(options_.depth_link, base, joints));
  // SRF_SIM_CAMERA_LAG (s): stamp the frame later than it was taken, like a real host that stamps on receipt
  static const double stamp_lag = std::atof(std::getenv("SRF_SIM_CAMERA_LAG") ? std::getenv("SRF_SIM_CAMERA_LAG") : "0");
  job.stamp = time + stamp_lag;
  job.instances = std::move(instances_);
  job.lighting = options_.lighting;
  job.options.supersample = 2;
  job.options.threads = 4;
  job.options.noise = options_.noisy ? 0.008F : 0.0F;
  job.options.saturation = options_.saturation;
  job.options.blur = options_.blur;
  job.options.seed = ++submit_seq_;
  {
    std::lock_guard<std::mutex> lock(job_mutex_);
    if (worker_stop_) return;
    job_ = std::move(job);  // when behind, keep only the newest
  }
  job_cv_.notify_one();
}

void SimulatedRealSenseHardware::expose(srender::Frame& frame, const srender::Camera& camera, double stamp) {
  const double dt = exposed_pose_ ? stamp - exposed_at_ : 0.0;
  if (dt > 0.0 && options_.exposure > 0.0) {
    const auto turned = exposed_pose_->inverse() * camera.world_from_optical;  // small: the off-diagonals are the turn about x and y
    const double du = turned.r[0][2] / dt * options_.exposure * camera.fx, dv = turned.r[1][2] / dt * options_.exposure * camera.fy;
    if (const int half = static_cast<int>(std::lround(std::hypot(du, dv) / 2.0)); half > 0) {
      const auto sharp = frame.rgb;
      for (int v = 0; v < frame.height; ++v)
        for (int u = 0; u < frame.width; ++u) {
          int sum[3] = {0, 0, 0};
          for (int k = -half; k <= half; ++k) {
            const int x = std::clamp(u + static_cast<int>(std::lround(du * k / (2.0 * half))), 0, frame.width - 1), y = std::clamp(v + static_cast<int>(std::lround(dv * k / (2.0 * half))), 0, frame.height - 1);
            for (int c = 0; c < 3; ++c) sum[c] += sharp[static_cast<std::size_t>((y * frame.width + x) * 3 + c)];
          }
          for (int c = 0; c < 3; ++c) frame.rgb[static_cast<std::size_t>((v * frame.width + u) * 3 + c)] = static_cast<std::uint8_t>(sum[c] / (2 * half + 1));
        }
    }
  }
  if (options_.auto_exposure_target > 0.0 && !frame.rgb.empty()) {
    double mean = 0.0;
    for (const auto value : frame.rgb) mean += value;
    const double wanted = std::clamp(options_.auto_exposure_target / std::max(1.0, mean / static_cast<double>(frame.rgb.size())), 0.5, 2.0);
    gain_ = exposed_pose_ ? gain_ + (wanted - gain_) * (1.0 - std::exp(-std::max(0.0, dt) / 0.3)) : wanted;
    for (auto& value : frame.rgb) value = static_cast<std::uint8_t>(std::min(255.0, value * gain_));
  }
  exposed_pose_ = camera.world_from_optical, exposed_at_ = stamp;
}

void SimulatedRealSenseHardware::worker_loop() {
  srender::Frame frame;
  while (true) {
    Job job;
    {
      std::unique_lock<std::mutex> lock(job_mutex_);
      job_cv_.wait(lock, [this] { return worker_stop_ || job_.has_value(); });
      if (worker_stop_ || !job_.has_value()) return;
      job = std::move(*job_);
      job_.reset();
    }
    const auto t0 = Clock::now();
    job.camera.cx += 0.5, job.camera.cy += 0.5;  // pixel centres: as in render_depth
    const std::string backend = srender::render_camera(job.camera, job.instances, job.lighting, frame, job.options);
    expose(frame, job.camera, job.stamp);
    RealSenseImage color;
    color.width = options_.width;
    color.height = options_.height;
    color.encoding = "rgb8";
    color.step = options_.width * 3;
    color.data = frame.rgb;
    color.stamp = job.stamp;
    const auto depth_mm = render_depth(options_.model, job.depth_camera, job.instances, job.lighting, job.options, options_.noisy ? &rng_ : nullptr, &held_noise_);
    RealSenseImage depth;
    depth.width = static_cast<std::uint32_t>(options_.model.depth_width);
    depth.height = static_cast<std::uint32_t>(options_.model.depth_height);
    depth.encoding = "16UC1";
    depth.step = depth.width * 2;
    depth.stamp = job.stamp;
    depth.data.resize(depth_mm.size() * 2);
    for (std::size_t i = 0; i < depth_mm.size(); ++i) {
      depth.data[i * 2 + 0] = static_cast<std::uint8_t>(depth_mm[i] & 0xFFu);  // little-endian
      depth.data[i * 2 + 1] = static_cast<std::uint8_t>((depth_mm[i] >> 8) & 0xFFu);
    }
    const auto now = Clock::now();
    render_ms_ += std::chrono::duration<double, std::milli>(now - t0).count();
    if (++render_count_ == 150) {
      std::fprintf(stderr, "[realsense] %s camera render %s: %.1f ms per frame pair\n", options_.model.product.c_str(), backend.c_str(), render_ms_ / render_count_);
      render_ms_ = 0.0;
      render_count_ = 0;
    }
    std::lock_guard<std::mutex> lock(mutex_);
    color_ = std::move(color);
    depth_ = std::move(depth);
    ++color_seq_;
    ++depth_seq_;
    ++frames_;
    frame_time_ = now;
  }
}

std::optional<RealSenseImage> SimulatedRealSenseHardware::take_color() {
  RealSenseImage color;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (color_seq_ == color_taken_ || color_.data.empty()) return std::nullopt;
    color_taken_ = color_seq_;
    color = color_;
  }
  // JPEG like the real device (raw rgb8 tripled the detector round trip)
  color.data = encode_jpeg_rgb(color.data.data(), color.width, color.height, color.step, 70);
  color.encoding = "jpeg";
  color.step = 0;
  return color;
}

std::optional<RealSenseImage> SimulatedRealSenseHardware::take_depth() {
  std::lock_guard<std::mutex> lock(mutex_);
  if (depth_seq_ == depth_taken_ || depth_.data.empty()) return std::nullopt;
  depth_taken_ = depth_seq_;
  return depth_;
}

std::optional<RealSenseImage> SimulatedRealSenseHardware::snapshot_color() const {
  std::lock_guard<std::mutex> lock(mutex_);
  if (color_.data.empty()) return std::nullopt;
  return color_;
}

std::optional<RealSenseImage> SimulatedRealSenseHardware::snapshot_depth() const {
  std::lock_guard<std::mutex> lock(mutex_);
  if (depth_.data.empty()) return std::nullopt;
  return depth_;
}

RealSenseStats SimulatedRealSenseHardware::stats() const {
  RealSenseStats result;
  std::lock_guard<std::mutex> lock(mutex_);
  result.running = running_.load();
  result.frames = frames_;
  result.color_frames = frames_;
  result.depth_frames = frames_;
  const double age = frames_ > 0 ? std::chrono::duration<double>(Clock::now() - frame_time_).count() : 1e9;
  result.color_age = age;
  result.depth_age = age;
  result.serial = options_.serial;
  result.firmware = "sim";
  result.product = "Simulated " + options_.model.product;
  return result;
}

std::string SimulatedRealSenseHardware::noise_summary() const {
  const DepthModel& m = options_.model;
  char buffer[320];
  std::snprintf(buffer, sizeof(buffer), "mount_error=%.1fmm/%.2fdeg", options_.mount_error_m * 1000.0, options_.mount_error_deg);
  const std::string mount = buffer;  // applies without noise too
  if (!options_.noisy) return "off " + mount;
  std::snprintf(buffer, sizeof(buffer), "depth sigma=%.1fmm correlation=%dx%dpx disparity_step=%.4fpx edge_band=%dpx flying=%.2f holes=%.4f false=%.3f/%.3f %s %ux%u@%.0fHz",
                m.depth_sigma * 1000.0, m.correlation_width, m.correlation_height, m.disparity_step, m.edge_band, m.flying_ratio, m.hole_ratio, m.false_ratio, m.false_shadow_ratio,
                mount.c_str(), options_.width, options_.height, options_.rate_hz);
  return buffer;
}

}  // namespace realsense_srf::simulator

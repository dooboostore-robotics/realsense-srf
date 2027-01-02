#pragma once
// A simulated RealSense camera: the same RealSenseBaseHardware interface as the real device, fed by srf-simulator.
//   - As a simulator plugin (srf_simulator::SimPlugin) it finds the robot's CameraMount and the world's SceneSource, or a tool
//     can attach() them directly. At each camera tick (simulation thread) it copies the scene and queues a render job;
//     a worker thread rasterises colour (RGB8) and depth (16UC1 mm, from the depth sensor's own pose and FOV).
//     When rendering falls behind, older jobs are dropped and only the newest is drawn.
//   - The robot itself is drawn from its URDF meshes (joint FK), so the arm and gripper show up in the image.
//   - take_color() returns JPEG like the real device; snapshot_color() returns raw rgb8 for panels.
#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <memory>
#include <mutex>
#include <optional>
#include <random>
#include <string>
#include <thread>
#include <vector>

#include "realsense_srf/hardware/realsense_base_hardware.hpp"
#include "realsense_srf/simulator/depth_model.hpp"
#include "srf_simulator/mounts/camera_mount.hpp"
#include "srf_simulator/render/scene_renderer.hpp"
#include "srf_simulator/render/scene_source.hpp"
#include "srf_simulator/sim_plugin.hpp"

namespace realsense_srf::simulator {

struct SimulatedRealSenseOptions {
  DepthModel model = DepthModel::d435();
  std::string serial = "sim";                                // reported like a real unit's serial; tells cameras apart on a multi-camera robot
  std::string urdf_path;                                     // robot description (meshes + camera links)
  std::string urdf_text, urdf_dir;                           // or the description text + the folder its mesh paths are relative to (used when urdf_text is set)
  std::string color_link = "camera_color_optical_frame";     // URDF links of the two sensors
  std::string depth_link = "camera_depth_optical_frame";
  std::vector<std::string> hidden_links;                     // URDF display-only links the real camera never sees
  bool noisy = true;
  std::uint32_t seed = 42;
  // Extrinsic calibration error: the real camera sits off its URDF link by a fixed random pose drawn from the seed (σ per axis; the URDF and TF don't know)
  double mount_error_m = 0.0, mount_error_deg = 0.0;
  srf_simulator::render::Lighting lighting;                  // scene light (give the same value as the truth view's SharedScene)
  std::uint32_t width = 640, height = 360;                   // colour stream size
  double rate_hz = 30.0;                                     // shown in noise_summary (the robot's CameraMount sets the real tick)
  // Colour look of a real unit (2026-12 recordings): washed-out colour and a slight lens blur
  float saturation = 0.6F;
  float blur = 0.7F;
  double exposure = 0.0;              // s: turning smears the colour image over this time (rotation only). A D435 indoors: 0.03. 0 = sharp
  double auto_exposure_target = 0.0;  // mean brightness (0–255) the colour gain drifts to, within about 0.3 s. 0 = fixed gain
};

class SimulatedRealSenseHardware final : public realsense_srf::RealSenseBaseHardware, public srf_simulator::SimPlugin {
 public:
  explicit SimulatedRealSenseHardware(SimulatedRealSenseOptions options);
  ~SimulatedRealSenseHardware() override;
  SimulatedRealSenseHardware(const SimulatedRealSenseHardware&) = delete;
  SimulatedRealSenseHardware& operator=(const SimulatedRealSenseHardware&) = delete;

  // srf_simulator::SimPlugin: needs the robot's CameraMount; draws the world's SceneSource when it has one
  void initialize(srf_simulator::SimHost& host, srf_simulator::RobotSlot& robot) override;  // attaches to that robot's mount
  [[nodiscard]] srf_simulator::RobotSlot* robot() const { return robot_; }  // the robot it is on (tabs follow the robot chosen in the window)
  void shutdown() override;
  // Without a Simulator (tools that step the world themselves)
  void attach(srf_simulator::mounts::CameraMount& camera, const srf_simulator::render::SceneSource* scene, const srf_simulator::World* world = nullptr);
  void detach();

  // realsense_srf::RealSenseBaseHardware
  void start() override;
  void stop() override;
  void connect() override { start(); }
  void disconnect() override { stop(); }
  [[nodiscard]] bool is_connected() const override { return running_.load(); }
  [[nodiscard]] std::optional<RealSenseImage> take_color() override;
  [[nodiscard]] std::optional<RealSenseImage> take_depth() override;
  [[nodiscard]] RealSenseStats stats() const override;
  [[nodiscard]] std::optional<CameraCalibration> calibration() const override { return calibration_; }  // the lenses and poses the images are drawn with

  // For panels: the latest frames, independent of what the driver node took
  [[nodiscard]] std::optional<RealSenseImage> snapshot_color() const;
  [[nodiscard]] std::optional<RealSenseImage> snapshot_depth() const;
  [[nodiscard]] std::string noise_summary() const;
  [[nodiscard]] const DepthModel& model() const { return options_.model; }
  // The truth view draws the same robot meshes (read once)
  [[nodiscard]] const srf_simulator::render::RobotMesh& robot_mesh() const { return *robot_mesh_; }
  // Mount error (in the colour optical frame; depth moves with it), replaces the one drawn from mount_error_m / _deg. Call from the simulation thread
  void set_mount_offset(const srf_simulator::render::Pose& color_from_mounted) { mount_ = color_from_mounted; }

 private:
  struct Job {
    std::vector<srf_simulator::render::Instance> instances;
    srf_simulator::render::Camera camera, depth_camera;
    srf_simulator::render::Lighting lighting;
    srf_simulator::render::RenderOptions options;
    double stamp = 0.0;
  };
  void render(double time);  // simulation thread: copy the scene, queue a job
  void worker_loop();        // worker thread: rasterise
  void expose(srf_simulator::render::Frame& frame, const srf_simulator::render::Camera& camera, double stamp);  // worker thread: motion blur, auto exposure

  SimulatedRealSenseOptions options_;
  std::unique_ptr<srf_simulator::render::RobotMesh> robot_mesh_;
  srf_simulator::mounts::CameraMount* camera_mount_ = nullptr;
  srf_simulator::RobotSlot* robot_ = nullptr;  // the robot this camera is on (set by initialize; nullptr after a manual attach)
  const srf_simulator::render::SceneSource* scene_ = nullptr;
  const srf_simulator::World* world_ = nullptr;  // fallback scene (walls as boxes, objects as cylinders) without a SceneSource
  std::mt19937 rng_;
  std::atomic<bool> running_{false};
  std::uint32_t submit_seq_ = 0;

  std::thread worker_;
  std::mutex job_mutex_;
  std::condition_variable job_cv_;
  std::optional<Job> job_;
  bool worker_stop_ = false;

  mutable std::mutex mutex_;
  RealSenseImage color_, depth_;
  std::uint64_t color_seq_ = 0, depth_seq_ = 0, color_taken_ = 0, depth_taken_ = 0, frames_ = 0;
  double render_ms_ = 0.0;
  int render_count_ = 0;
  std::chrono::steady_clock::time_point frame_time_{};

  std::vector<srf_simulator::render::Instance> instances_;
  srf_simulator::render::Pose mount_;
  CameraCalibration calibration_;
  HeldNoise held_noise_;  // worker thread, like the three below
  std::optional<srf_simulator::render::Pose> exposed_pose_;
  double exposed_at_ = 0.0, gain_ = 1.0;
};

}  // namespace realsense_srf::simulator

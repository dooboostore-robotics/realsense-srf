#pragma once

#include <memory>
#include <string>

#include "realsense_srf/realsense_camera.hpp"

namespace realsense_srf {

// Intel RealSense D435. Reads the UVC video streams via librealsense2,
// processes them on a worker thread (color: decimation + JPEG, depth: raw 16UC1)
// and keeps only the latest frame. take_color/take_depth only copy the cache.
// Topic publishing, frames and diagnostics belong to the Sensor layer (RealSenseSensor).
class RealSenseDevice final : public RealSenseCamera {
 public:
  struct Options {
    // The stream the D435 supports reliably is 640x480.
    // Decimate color/depth before publishing to cut Pi bandwidth and JPEG cost.
    // Depth stream size. 640x480 is the only 4:3 mode, so keep it to keep the FOV (depth_hfov etc.) unchanged.
    int width = 640;
    int height = 480;
    // Color stream size: capture at the publish size (320x240) directly — librealsense converts 640x480 RGB and
    // we never shrink it again. color_decimation only shrinks further from this size (default 1).
    int color_width = 320;
    int color_height = 240;
    int fps = 15;
    // "jpeg", or "rgb8": every pixel as the camera gave it, for lossless recordings (848x480 at 30 fps = 37 MB/s)
    std::string color_encoding = "jpeg";
    int jpeg_quality = 70;
    int color_decimation = 1;  // JPEG at 320x240 as-is
    int depth_decimation = 4;  // 640x480 -> 160x120 16UC1
    bool enable_color = true;
    bool enable_depth = true;
    // Like ROS rgb_camera.auto_exposure_priority: true lets the color stream drop below fps for a longer exposure in dim light
    // (30 → 15 · 10 · 7.5 — the point cloud, paired with color, drops with it). false keeps fps, the image gets darker.
    bool auto_exposure_priority = true;
    // Empty = first device. Set only when several are connected.
    std::string serial;
  };

  RealSenseDevice();
  explicit RealSenseDevice(Options options);
  ~RealSenseDevice() override;

  RealSenseDevice(const RealSenseDevice&) = delete;
  RealSenseDevice& operator=(const RealSenseDevice&) = delete;

  void start() override;
  void stop() override;
  void connect() override;
  void disconnect() override;
  [[nodiscard]] bool is_connected() const override;

  [[nodiscard]] std::optional<RealSenseImage> take_color() override;
  [[nodiscard]] std::optional<RealSenseImage> take_depth() override;
  [[nodiscard]] RealSenseStats stats() const override;

  // Fields of view of the running streams from the unit's own calibration (deg; 0 = not running). They differ per resolution.
  struct FieldsOfView {
    double color_h = 0.0, depth_h = 0.0, depth_v = 0.0;
  };
  [[nodiscard]] FieldsOfView fields_of_view() const;
  [[nodiscard]] std::optional<CameraCalibration> calibration() const override;

 private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

}  // namespace realsense_srf

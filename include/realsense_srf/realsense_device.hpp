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
    int jpeg_quality = 70;
    int color_decimation = 1;  // JPEG at 320x240 as-is
    int depth_decimation = 4;  // 640x480 -> 160x120 16UC1
    bool enable_color = true;
    bool enable_depth = true;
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

 private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

}  // namespace realsense_srf

#pragma once

#include <cstdint>
#include <optional>
#include <string>
#include <vector>

#include "srf_engine/hardware/hardware.hpp"

namespace realsense_srf {

// One camera frame. encoding/step conventions match srf_engine::msgs::Image.
struct RealSenseImage {
  std::uint32_t width = 0;
  std::uint32_t height = 0;
  std::string encoding;
  std::uint32_t step = 0;
  std::vector<std::uint8_t> data;
  // Capture time (s, same clock as the engine: real = system time, simulator = sim time). 0 = unknown (receive time is used)
  //   Matching the image to the arm pose (TF) at that moment needs the capture time, not the receive time.
  double stamp = 0.0;
};

struct RealSenseStats {
  bool running = false;
  std::uint64_t frames = 0;
  std::uint64_t color_frames = 0;
  std::uint64_t depth_frames = 0;
  double color_age = 0.0;
  double depth_age = 0.0;
  std::string serial;
  std::string firmware;
  std::string product;
};

// Device interface shared by the real RealSenseDevice and the simulator's SimulatorRealSense.
// Hardware covers only the physical layer; topic publishing belongs to the Sensor layer.
class RealSenseCamera : public srf_engine::hardware::Hardware {
 public:
  // Returns only when a new frame is available, otherwise nullopt.
  // Implementations must only copy a cache their worker already processed (no encoding on the consumer thread).
  // color: JPEG or RGB8/BGR8, depth: 16UC1 little-endian mm.
  [[nodiscard]] virtual std::optional<RealSenseImage> take_color() = 0;
  [[nodiscard]] virtual std::optional<RealSenseImage> take_depth() = 0;
  [[nodiscard]] virtual RealSenseStats stats() const = 0;
};

}  // namespace realsense_srf

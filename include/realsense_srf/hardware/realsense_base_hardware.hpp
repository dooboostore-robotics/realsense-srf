#pragma once

#include <cstdint>
#include <optional>
#include <string>
#include <vector>

#include "realsense_srf/align_depth.hpp"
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

enum class RealSenseState {
  Unknown,    // the camera does not say (simulators): running and the frame ages tell
  Starting,   // no frame has come yet
  Streaming,
  Lost,       // frames came and stopped: it is looking for the camera
  Stopped,    // on purpose
};

struct RealSenseStats {
  bool running = false;  // the camera is open
  RealSenseState state = RealSenseState::Unknown;
  double waiting = 0.0;          // s without frames (Starting, Lost)
  std::uint64_t reconnects = 0;  // how often it came back after Lost
  std::string trouble;           // why there are no frames
  std::uint64_t frames = 0;
  std::uint64_t color_frames = 0;
  std::uint64_t depth_frames = 0;
  double color_age = 0.0;
  double depth_age = 0.0;
  std::string serial;
  std::string firmware;
  std::string product;
  std::string usb;  // link of the real device, e.g. "3.2" or "2.1" (a long or USB 2 cable: depth may not arrive); empty = unknown
};

// Device interface shared by the real RealSenseHardware and the simulator's SimulatorRealSense.
// Hardware covers only the physical layer; topic publishing belongs to the Sensor layer.
class RealSenseBaseHardware : public srf_engine::hardware::Hardware {
 public:
  // Returns only when a new frame is available, otherwise nullopt.
  // Implementations must only copy a cache their worker already processed (no encoding on the consumer thread).
  // color: JPEG or RGB8/BGR8, depth: 16UC1 little-endian mm.
  [[nodiscard]] virtual std::optional<RealSenseImage> take_color() = 0;
  [[nodiscard]] virtual std::optional<RealSenseImage> take_depth() = 0;
  [[nodiscard]] virtual RealSenseStats stats() const = 0;
  // The unit's own calibration, nullopt = none (simulator) or no camera was open yet: then fields of view and TF are used.
  // An ideal pinhole put the colour of a real D435 1.2° beside its shape: 4 cm at 2 m, and the SLAM heading drifted by 18° over 100 m.
  [[nodiscard]] virtual std::optional<CameraCalibration> calibration() const { return std::nullopt; }
};

}  // namespace realsense_srf

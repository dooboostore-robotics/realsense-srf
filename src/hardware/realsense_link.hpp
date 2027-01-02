#pragma once

#include <chrono>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include "realsense_srf/hardware/realsense_hardware.hpp"

// Private: everything RealSenseHardware asks of librealsense. The tests put a fake camera here (tests/test_realsense_hardware.cpp).
namespace realsense_srf {

struct RealSenseInfo {
  std::string serial, firmware, product, usb;
};
struct RealSenseLens {
  RealSenseHardware::FieldsOfView fov;
  std::optional<CameraCalibration> calibration;
};
struct RealSenseFrames {
  std::optional<RealSenseImage> color, depth;
};

// Used by one thread. Every call may throw std::exception, with the reason in its text.
class RealSenseLink {
 public:
  virtual ~RealSenseLink() = default;  // closes the camera
  [[nodiscard]] virtual std::vector<RealSenseInfo> list() = 0;                // what is on USB now
  [[nodiscard]] virtual RealSenseLens open(const std::string& serial) = 0;    // starts the streams
  [[nodiscard]] virtual std::optional<RealSenseFrames> poll() = 0;            // the newest frames, nullopt = none yet; never waits
};
[[nodiscard]] std::unique_ptr<RealSenseLink> make_realsense_link(const RealSenseHardware::Options& options);

struct RealSenseTimes {
  std::chrono::milliseconds retry{1000};        // between two looks for the camera
  std::chrono::milliseconds silent{2000};       // no frame for this long: open it again
  std::chrono::milliseconds first_frame{5000};  // ... the first one after opening takes longer
  std::chrono::milliseconds other{10000};       // no serial given: this long only the camera that was there before
  std::chrono::milliseconds open{5000};         // start() waits this long for the first try
  std::chrono::milliseconds leave{1500};        // stop() waits this long; librealsense cannot be interrupted while it opens a camera
};
inline RealSenseTimes realsense_times;  // changed by the tests only

}  // namespace realsense_srf

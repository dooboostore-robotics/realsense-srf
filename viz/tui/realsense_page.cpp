#include "tui/realsense_page.hpp"

#include "core/realsense_report.hpp"
#include "srf_viz/core/models/diagnostics/device_status.hpp"

namespace realsense_srf::viz {

RealSensePage::RealSensePage(const srf_viz::core::DeviceStatus& status) : Menu("RealSense (카메라)", Place::Main), status_(status) {}

srf_viz::tui::Lines RealSensePage::center_lines() {
  const auto status = status_.current();
  if (!status) return {{status_.name() + ": 데이터 없음 (3 초 동안 diagnostics 에 없다)", srf_viz::core::Tone::Dim}};
  return RealSenseReport(*status).lines();
}

}  // namespace realsense_srf::viz

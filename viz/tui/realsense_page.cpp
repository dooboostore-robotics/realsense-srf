#include "tui/realsense_page.hpp"

#include <utility>

#include "core/realsense_report.hpp"
#include "srf_viz/core/models/diagnostics/device_status.hpp"

namespace realsense_srf::viz {

RealSensePage::RealSensePage(const srf_viz::core::DeviceStatus& status) : Menu("RealSense Camera", Place::Main), status_(status) {}

srf_viz::tui::Lines RealSensePage::center_lines() {
  const auto status = status_.current();
  if (!status) return {{status_.name() + ": 데이터 없음 (3 초 동안 diagnostics 에 없다)", srf_viz::core::Tone::Dim}};
  auto lines = RealSenseReport(*status).lines();
  for (const auto& [label, key] : {std::pair{"색 흐름", "color_fps"}, std::pair{"깊이 흐름", "depth_fps"}}) {
    lines.push_back({.text = label, .figure = srf_viz::core::Wave{status_.history(key)}, .value = srf_viz::core::DeviceStatus::value(*status, key) + " fps"});
  }
  return lines;
}

}  // namespace realsense_srf::viz

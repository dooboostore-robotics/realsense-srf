#include "tui/realsense_page.hpp"

#include <utility>

#include "core/realsense_report.hpp"
#include "srf_viz/core/i18n.hpp"
#include "srf_viz/core/models/diagnostics/device_status.hpp"

namespace realsense_srf::viz {

RealSensePage::RealSensePage(const srf_viz::core::DeviceStatus& status) : Menu(srf_viz::i18n::tr_later("realsense-srf.common.realsense_camera"), Place::Main), status_(status) {}

srf_viz::tui::Lines RealSensePage::center_lines() {
  const auto status = status_.current();
  if (!status) return {{status_.name() + srf_viz::tr("realsense-srf.realsense.no_data_not_in_diagnostics"), srf_viz::core::Tone::Dim}};
  auto lines = RealSenseReport(*status).lines();
  for (const auto& [label, key] : {std::pair{srf_viz::tr("realsense-srf.realsense.color_rate"), "color_fps"}, std::pair{srf_viz::tr("realsense-srf.realsense.depth_rate"), "depth_fps"}}) {
    lines.push_back({.text = label, .figure = srf_viz::core::Wave{status_.history(key)}, .value = srf_viz::core::DeviceStatus::value(*status, key) + " fps"});
  }
  return lines;
}

}  // namespace realsense_srf::viz

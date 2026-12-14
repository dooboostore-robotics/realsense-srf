#pragma once

#include <string>

#include "srf_viz/tui/tui_plugin.hpp"

namespace realsense_srf::viz {

// Adds the "realsense" terminal-viewer tab: the camera's diagnostics status (level, message, color/depth fps
// and frame age). Reads only the diagnostics topic. status_name is the DiagnosticStatus name ("RealSense D435").
void register_tui_plugin(srf_viz::tui::TuiPluginRegistry& registry, std::string status_name = "RealSense D435");

}  // namespace realsense_srf::viz

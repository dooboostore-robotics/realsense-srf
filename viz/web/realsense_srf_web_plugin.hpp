#pragma once

#include <string>

#include "srf/viz_web/viz_web_plugins.hpp"

namespace realsense_srf::viz {

// RealSense panel for the web viewer: the browser module /plugins/realsense.js (this repo's viz/web/www, which
// configure() adds to the gateway's static folders) shows the camera's diagnostics status — level, message,
// color/depth fps and frame age. diagnostics is forwarded by the gateway by default.
// A status_name other than the default reaches the module as ?status=<name>.
class RealSenseWebPlugin final : public srf::viz_web::VizWebPlugin {
 public:
  explicit RealSenseWebPlugin(const std::string& status_name = "RealSense D435");
  void configure(srf::viz_web::VizWebHost& host) override;
};

// Adds the plugin as "realsense".
void register_web_plugin(srf::viz_web::VizWebPluginRegistry& registry, std::string status_name = "RealSense D435");

}  // namespace realsense_srf::viz

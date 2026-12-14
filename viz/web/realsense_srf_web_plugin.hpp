#pragma once

#include <string>

#include "srf/viz_web/viz_web_plugins.hpp"

namespace realsense_srf::viz {

// RealSense panel for the web viewer: the browser module /plugins/realsense.js (this repo's viz/web/www, which
// configure() adds to the gateway's static folders) shows
//   - the camera's diagnostics status — level, message, color/depth fps and frame age (diagnostics is forwarded by default);
//   - when a DepthProcessorNode runs: one toggle per processing step (mask, range, floor fit, body, gap filling) through
//     the node's parameters (params/set), and this frame's floor correction and filled pixels (<processed_topic>/pose,
//     forwarded by configure()).
// Names other than the defaults reach the module as ?status= · ?node= · ?process=.
struct RealSenseWebOptions {
  std::string status_name = "RealSense D435";                          // RealSenseSensor's DiagnosticStatus name
  std::string depth_processor = "depth_processor";                     // DepthProcessorNode name
  std::string processed_topic = "camera/depth/image_rect_raw/process";  // its output_topic
};

class RealSenseWebPlugin final : public srf::viz_web::VizWebPlugin {
 public:
  explicit RealSenseWebPlugin(RealSenseWebOptions options = {});
  void configure(srf::viz_web::VizWebHost& host) override;

 private:
  RealSenseWebOptions options_;
};

// Adds the plugin as "realsense".
void register_web_plugin(srf::viz_web::VizWebPluginRegistry& registry, RealSenseWebOptions options = {});

}  // namespace realsense_srf::viz

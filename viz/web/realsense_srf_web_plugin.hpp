#pragma once

#include <string>

#include "srf_viz/web/viz_web_plugins.hpp"

namespace realsense_srf::viz {

// RealSense for the web viewer: the browser module /realsense_srf.js (made from viz/web/front/index.ts; this repo's artifacts/viz/web, which
// configure() adds to the gateway's static folders) adds
//   - a "RealSense Camera" tab (viz/web/front/Cameras.ts): color, depth (processed when a DepthProcessorNode runs) and the colored point
//     cloud (orbit · pan · zoom), with fps; configure() forwards those topics;
// and a RealSense panel that shows
//   - the camera's diagnostics status — level, message, color/depth fps and frame age (diagnostics is forwarded by default);
//   - when a DepthProcessorNode runs: one toggle per processing step (mask, range, floor fit, body, gap filling) through
//     the node's parameters (params/set), and this frame's floor correction and filled pixels (<processed_topic>/pose,
//     forwarded by configure()).
// Names other than the defaults reach the module as ?status= · ?node= · ?process= · ?color= · ?depth= · ?points=.
struct RealSenseWebOptions {
  std::string status_name = "RealSense D435";                          // RealSenseSensor's DiagnosticStatus name
  std::string depth_processor = "depth_processor";                     // DepthProcessorNode name
  std::string processed_topic = "camera/depth/image_rect_raw/process";  // its output_topic
  std::string color_topic = "camera/color/image_raw";                  // RealSenseNode topics
  std::string depth_topic = "camera/depth/image_rect_raw";
  std::string points_topic = "camera/depth/color/points";
};

class RealSenseWebPlugin final : public srf_viz::web::VizWebPlugin {
 public:
  explicit RealSenseWebPlugin(RealSenseWebOptions options = {});
  void configure(srf_viz::web::VizWebHost& host) override;

 private:
  RealSenseWebOptions options_;
};

// Adds the plugin as "realsense".
void register_web_plugin(srf_viz::web::VizWebPluginRegistry& registry, RealSenseWebOptions options = {});

}  // namespace realsense_srf::viz

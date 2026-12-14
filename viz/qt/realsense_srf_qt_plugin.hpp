#pragma once

#include <memory>
#include <string>

#include "srf_viz/qt/viz_plugin.hpp"

class QDockWidget;
class QLabel;
class QTimer;

namespace realsense_srf::viz {

// RealSense dock for the Qt viewer: the camera's diagnostics status (RealSenseSensor) — level, message,
// color/depth fps and frame age. Reads only the diagnostics topic, so it works from a remote viewer.
// status_name is the DiagnosticStatus name the sensor publishes ("RealSense D435").
class RealSenseQtPlugin final : public srf_viz::qt::VizPlugin {
 public:
  explicit RealSenseQtPlugin(std::string status_name = "RealSense D435");
  void initialize(srf_viz::qt::VizHost& host) override;
  void shutdown() override;

 private:
  struct State;
  void refresh();

  std::string status_name_;
  std::shared_ptr<State> state_;
  QDockWidget* dock_ = nullptr;
  QTimer* timer_ = nullptr;
  QLabel* status_ = nullptr;
  QLabel* color_ = nullptr;
  QLabel* depth_ = nullptr;
  QLabel* frames_ = nullptr;
  QLabel* device_ = nullptr;
  QLabel* topics_ = nullptr;
};

// Adds the plugin as "realsense" (select it with --plugins …,realsense).
void register_qt_plugin(srf_viz::qt::VizPluginRegistry& registry, std::string status_name = "RealSense D435");

}  // namespace realsense_srf::viz

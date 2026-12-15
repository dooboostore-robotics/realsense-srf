#pragma once

#include <memory>
#include <string>

#include "srf_viz/qt/viz_plugin.hpp"

class QDockWidget;
class QLabel;
class QPushButton;
class QTimer;

namespace realsense_srf::viz {

// RealSense dock for the Qt viewer: the camera's diagnostics status (RealSenseSensor) — level, message,
// color/depth fps and frame age — and color · depth · point cloud on/off buttons (RealSenseNode parameters
// enable_color · enable_depth · pointcloud on camera_node; the state comes back in the same status).
// Works from a remote viewer. status_name is the DiagnosticStatus name the sensor publishes ("RealSense D435").
class RealSenseQtPlugin final : public srf_viz::qt::VizPlugin {
 public:
  explicit RealSenseQtPlugin(std::string status_name = "RealSense D435", std::string camera_node = "realsense");
  void initialize(srf_viz::qt::VizHost& host) override;
  void shutdown() override;

 private:
  struct State;
  void refresh();

  void toggle(const char* key, const char* parameter);

  std::string status_name_;
  std::string camera_node_;
  srf_viz::qt::VizHost* host_ = nullptr;
  std::shared_ptr<State> state_;
  QDockWidget* dock_ = nullptr;
  QTimer* timer_ = nullptr;
  QLabel* status_ = nullptr;
  QLabel* color_ = nullptr;
  QLabel* depth_ = nullptr;
  QLabel* frames_ = nullptr;
  QLabel* device_ = nullptr;
  QLabel* topics_ = nullptr;
  QLabel* streams_ = nullptr;
  QPushButton* color_button_ = nullptr;
  QPushButton* depth_button_ = nullptr;
  QPushButton* cloud_button_ = nullptr;
};

// Adds the plugin as "realsense" (select it with --plugins …,realsense).
void register_qt_plugin(srf_viz::qt::VizPluginRegistry& registry, std::string status_name = "RealSense D435",
                        std::string camera_node = "realsense");

}  // namespace realsense_srf::viz

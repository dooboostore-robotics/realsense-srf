#pragma once

#include <QString>

#include <map>
#include <memory>
#include <string>

#include "live_points.hpp"
#include "srf_viz/qt/viz_plugin.hpp"

class QDockWidget;
class QLabel;
class QPushButton;
class QTimer;
class QWidget;

namespace realsense_srf::viz {

class CameraTab;

// RealSense dock for the Qt viewer: the camera's diagnostics status (RealSenseSensor) — level, message,
// color/depth fps and frame age — and color · depth · point cloud on/off buttons (RealSenseNode parameters
// enable_color · enable_depth · pointcloud on camera_node; the state comes back in the same status).
// And the tab "RealSense Camera" (camera_tab.hpp). Works from a remote viewer. status_name is the DiagnosticStatus name the sensor publishes ("RealSense D435").
// When a DepthProcessorNode (depth_processor) runs, a "Depth processing" section shows one on/off button per step (its parameters)
// and this frame's floor correction / filled pixels from <process_topic>/pose — hidden until that topic arrives (same as web).
class RealSenseQtPlugin final : public srf_viz::qt::VizPlugin {
 public:
  explicit RealSenseQtPlugin(std::string status_name = "RealSense D435", std::string camera_node = "realsense",
                             std::string depth_processor = "depth_processor",
                             std::string process_topic = "camera/depth/image_rect_raw/process");
  void initialize(srf_viz::qt::VizHost& host) override;
  void shutdown() override;

 private:
  struct State;
  void refresh();

  void toggle(const char* key, const char* parameter);
  void toggle_step(const char* key, const char* label);
  void set_parameter(const std::string& node, const char* parameter, bool on, const QString& label);
  void refresh_processing();

  std::string status_name_;
  std::string camera_node_;
  std::string depth_processor_;
  std::string process_topic_;
  std::string pose_topic_;
  srf_viz::qt::VizHost* host_ = nullptr;
  std::shared_ptr<State> state_;
  std::shared_ptr<LivePoints> points_;
  CameraTab* tab_ = nullptr;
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
  QWidget* processing_ = nullptr;  // Depth processing 칸 (pose 가 오기 전엔 숨김)
  std::map<std::string, std::pair<QLabel*, QPushButton*>> steps_;  // 파라미터 키 → 행 · 버튼
  QLabel* floor_ = nullptr;
  QLabel* filled_ = nullptr;
  QLabel* fitted_ = nullptr;
};

// Adds the plugin as "realsense" (select it with --plugins …,realsense).
void register_qt_plugin(srf_viz::qt::VizPluginRegistry& registry, std::string status_name = "RealSense D435",
                        std::string camera_node = "realsense", std::string depth_processor = "depth_processor",
                        std::string process_topic = "camera/depth/image_rect_raw/process");

}  // namespace realsense_srf::viz

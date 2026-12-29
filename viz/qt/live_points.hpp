#pragma once

#include <QMatrix4x4>

#include <map>
#include <mutex>
#include <string>
#include <vector>

#include "srf_engine/msgs.hpp"
#include "srf_viz/core/point_boxes.hpp"
#include "srf_viz/qt/scene_canvas.hpp"

class QPainter;

namespace srf_viz::qt {
class VizHost;
}

namespace realsense_srf::viz {

// The colour points of the cameras in the 3D view (as in the web), live: of every App, each at the pose of its camera
class LivePoints {
 public:
  static constexpr const char* kSwitch = "camera_points";  // above the views

  void take(const srf_engine::msgs::PointCloud2& cloud);  // inside the subscription
  void paint(srf_viz::qt::VizHost& host, QPainter& painter, const QMatrix4x4& map_to_clip);

 private:
  struct Cloud {
    srf_viz::core::ColorPoints points;
    std::string frame;
  };
  void read_new();

  std::mutex mutex_;
  std::map<std::string, srf_engine::msgs::PointCloud2> fresh_;  // App → its newest one, not read yet
  std::map<std::string, Cloud> clouds_;
  srf_viz::qt::SceneCanvas canvas_;
  std::vector<std::string> painted_;
  double scale_ = 0.0;
};

}  // namespace realsense_srf::viz

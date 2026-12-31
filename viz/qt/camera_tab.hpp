#pragma once
#include <QWidget>

#include <map>
#include <memory>
#include <string>
#include <vector>

#include "camera_topics.hpp"
#include "core/camera_inbox.hpp"
#include "srf_engine/topic/subscription.hpp"

class QCheckBox;
class QLabel;
class QVBoxLayout;

namespace srf_viz::qt {
class VizModel;
}

namespace realsense_srf::viz {

class CameraSet;

// The tab "RealSense Camera" (web <realsense-srf-camera>): one CameraSet for each chosen App, the reference first.
// Pictures are heavy on Wi-Fi: they are received only while the tab is to be seen, and only what a box asks for
class CameraTab final : public QWidget {
 public:
  CameraTab(srf_viz::qt::VizModel& model, const std::string& title, CameraTopics topics);
  void stop();  // no more messages: the plugin shuts down

 private:
  void refresh();  // 20 times a second
  void tick();     // once a second
  void place_sets();
  void receive();  // subscribes to what is wanted now, and to nothing else
  [[nodiscard]] std::vector<std::string> shown() const;

  srf_viz::qt::VizModel& model_;
  const CameraTopics topics_;
  std::shared_ptr<CameraInbox> inbox_ = std::make_shared<CameraInbox>();
  std::map<std::string, srf_engine::Subscription<srf_engine::msgs::Image>> images_;  // topic → its subscription
  srf_engine::Subscription<srf_engine::msgs::PointCloud2> points_;
  bool points_received_ = false;
  bool stopped_ = false;

  QLabel* apps_ = nullptr;
  QLabel* missing_ = nullptr;
  QLabel* nothing_ = nullptr;
  QCheckBox* particles_ = nullptr;
  QVBoxLayout* column_ = nullptr;
  std::vector<CameraSet*> sets_;  // from top to bottom
};

}  // namespace realsense_srf::viz

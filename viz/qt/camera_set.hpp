#pragma once
#include <QElapsedTimer>
#include <QWidget>

#include <array>
#include <optional>
#include <string>

#include "camera_topics.hpp"
#include "core/camera_inbox.hpp"

class QCheckBox;
class QGridLayout;
class QLabel;

namespace realsense_srf::viz {

class CameraPane;
class OrbitCloudView;
class PictureView;

// The camera of one App: color, depth and point cloud side by side, each with its own on and off (web <realsense-srf-camera-set>).
// What is off is remembered by the name of the App
class CameraSet final : public QWidget {
  Q_OBJECT
 public:
  CameraSet(std::string app, const CameraTopics& topics, QWidget* parent);
  [[nodiscard]] const std::string& app() const { return app_; }
  [[nodiscard]] bool on() const;
  [[nodiscard]] bool wants(CameraStream stream) const;
  void show_name(const QString& label);
  void show_news(const CameraNews& news, bool every_other);  // every_other: depth pixels
  void tick();                                               // once a second: the rates and the state

 signals:
  void changed();  // wants() is new

 protected:
  void resizeEvent(QResizeEvent* event) override;

 private:
  void fold();
  void place();  // as many panes in a line as fit
  void write();  // the texts that hold a value
  [[nodiscard]] CameraPane& pane(CameraStream stream) const { return *panes_[static_cast<std::size_t>(stream)]; }

  const std::string app_;
  const CameraTopics topics_;
  QCheckBox* shown_ = nullptr;
  QLabel* state_ = nullptr;
  QLabel* rates_ = nullptr;
  QWidget* grid_ = nullptr;
  QGridLayout* cells_ = nullptr;
  int columns_ = 0;
  std::array<CameraPane*, kCameraStreams> panes_{};
  PictureView* color_ = nullptr;
  PictureView* depth_ = nullptr;
  OrbitCloudView* cloud_ = nullptr;
  bool aligned_ = false;
  std::array<int, kCameraStreams> count_{};
  QElapsedTimer picture_at_;  // of the last color or depth picture. Not started = none yet
};

}  // namespace realsense_srf::viz

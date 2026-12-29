#pragma once
#include <QPoint>
#include <QWidget>

#include <array>

#include "srf_viz/core/point_boxes.hpp"

namespace realsense_srf::viz {

// The points of a camera in its own frame (x right · y down · z forward), seen from where the camera is until a hand turns them:
// left drag turns, right or shift drag moves, the wheel comes nearer, a double click goes back
class OrbitCloudView final : public QWidget {
 public:
  using QWidget::QWidget;
  void show_points(srf_viz::core::ColorPoints points);
  void go_home();

 protected:
  void paintEvent(QPaintEvent* event) override;
  void mousePressEvent(QMouseEvent* event) override;
  void mouseMoveEvent(QMouseEvent* event) override;
  void mouseDoubleClickEvent(QMouseEvent* event) override;
  void wheelEvent(QWheelEvent* event) override;

 private:
  static constexpr double kHome = 0.6;  // m
  struct Orbit {
    double yaw = 0.0, pitch = 0.0, distance = kHome;
    std::array<double, 3> center{0.0, 0.0, kHome};
  };
  [[nodiscard]] QSize picture_size() const;  // 16:9, as large as it fits
  [[nodiscard]] srf_viz::core::ScreenMatrix screen(QSize size) const;

  srf_viz::core::ColorPoints points_;
  Orbit orbit_;
  QPoint last_;
};

}  // namespace realsense_srf::viz

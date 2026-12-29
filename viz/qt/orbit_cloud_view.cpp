#include "orbit_cloud_view.hpp"

#include <QMouseEvent>
#include <QPainter>
#include <QWheelEvent>

#include <algorithm>
#include <cmath>
#include <utility>

#include "srf_viz/qt/scene_canvas.hpp"

namespace realsense_srf::viz {

constexpr double kFocal = 0.71;  // of the width: the angle of the color camera

void OrbitCloudView::show_points(srf_viz::core::ColorPoints points) {
  points_ = std::move(points);
  update();
}

void OrbitCloudView::go_home() {
  orbit_ = {};
  update();
}

QSize OrbitCloudView::picture_size() const { return QSize(16, 9).scaled(size(), Qt::KeepAspectRatio).expandedTo({1, 1}); }

srf_viz::core::ScreenMatrix OrbitCloudView::screen(QSize size) const {
  const double cy = std::cos(orbit_.yaw), sy = std::sin(orbit_.yaw), cp = std::cos(orbit_.pitch), sp = std::sin(orbit_.pitch);
  const std::array<double, 3> right{cy, 0.0, sy}, down{sp * sy, cp, -sp * cy}, ahead{-cp * sy, sp, cp * cy};
  const auto& [ox, oy, oz] = orbit_.center;
  const auto offset = [&](const std::array<double, 3>& axis) { return -(axis[0] * ox + axis[1] * oy + axis[2] * oz); };
  const double focal = kFocal * size.width();
  srf_viz::core::ScreenMatrix out;
  for (std::size_t i = 0; i < 4; ++i) {
    const double depth = i < 3 ? ahead[i] : offset(ahead) + orbit_.distance;
    out[0][i] = focal * (i < 3 ? right[i] : offset(right)) + size.width() / 2.0 * depth;
    out[1][i] = focal * (i < 3 ? down[i] : offset(down)) + size.height() / 2.0 * depth;
    out[2][i] = depth;
  }
  return out;
}

void OrbitCloudView::paintEvent(QPaintEvent*) {
  QPainter painter(this);
  painter.fillRect(rect(), Qt::black);
  if (points_.count() == 0) {
    painter.setPen(QColor("#667286"));
    painter.drawText(rect(), Qt::AlignCenter, QObject::tr("realsense-srf.realsense_camera.no_image"));
    return;
  }
  const QSize size = picture_size();
  srf_viz::core::PointCanvas canvas(size.width(), size.height());
  const float side = std::max(2.0F, static_cast<float>(size.width()) / 320.0F);
  srf_viz::core::draw_points(points_, screen(size), canvas, {0.0F, side, side});
  QRect at(QPoint(), size);
  at.moveCenter(rect().center());
  painter.drawImage(at, srf_viz::qt::to_image(canvas));
}

void OrbitCloudView::mousePressEvent(QMouseEvent* event) { last_ = event->pos(); }

void OrbitCloudView::mouseMoveEvent(QMouseEvent* event) {
  const QPoint moved = event->pos() - std::exchange(last_, event->pos());
  if ((event->buttons() & Qt::RightButton) != 0 || (event->modifiers() & Qt::ShiftModifier) != 0) {
    const double cy = std::cos(orbit_.yaw), sy = std::sin(orbit_.yaw), cp = std::cos(orbit_.pitch), sp = std::sin(orbit_.pitch);
    const std::array<double, 3> right{cy, 0.0, sy}, down{sy * sp, cp, -cy * sp};
    const double scale = orbit_.distance / (kFocal * picture_size().width());
    for (std::size_t i = 0; i < 3; ++i) orbit_.center[i] -= (right[i] * moved.x() + down[i] * moved.y()) * scale;
  } else {
    orbit_.yaw += moved.x() * 0.01;
    orbit_.pitch = std::clamp(orbit_.pitch - moved.y() * 0.01, -1.5, 1.5);
  }
  update();
}

void OrbitCloudView::mouseDoubleClickEvent(QMouseEvent*) { go_home(); }

void OrbitCloudView::wheelEvent(QWheelEvent* event) {
  orbit_.distance = std::clamp(orbit_.distance * std::exp(-event->angleDelta().y() * 0.001), 0.05, 10.0);
  event->accept();
  update();
}

}  // namespace realsense_srf::viz

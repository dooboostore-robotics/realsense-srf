#include "picture_view.hpp"

#include <QPainter>

#include <utility>

namespace realsense_srf::viz {

void PictureView::show_picture(QImage picture) {
  picture_ = std::move(picture);
  update();
}

void PictureView::paintEvent(QPaintEvent*) {
  QPainter painter(this);
  painter.fillRect(rect(), Qt::black);
  if (picture_.isNull()) {
    painter.setPen(QColor("#667286"));
    painter.drawText(rect(), Qt::AlignCenter, QObject::tr("realsense-srf.realsense_camera.no_image"));
    return;
  }
  QRect at(QPoint(), picture_.size().scaled(size(), Qt::KeepAspectRatio));
  at.moveCenter(rect().center());
  painter.setRenderHint(QPainter::SmoothPixmapTransform);
  painter.drawImage(at, picture_);
}

}  // namespace realsense_srf::viz

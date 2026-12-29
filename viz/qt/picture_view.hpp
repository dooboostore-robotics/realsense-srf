#pragma once
#include <QImage>
#include <QWidget>

namespace realsense_srf::viz {

// A picture as large as it fits, on black
class PictureView final : public QWidget {
 public:
  using QWidget::QWidget;
  void show_picture(QImage picture);

 protected:
  void paintEvent(QPaintEvent* event) override;

 private:
  QImage picture_;
};

}  // namespace realsense_srf::viz

#pragma once
#include <QFrame>

class QCheckBox;
class QHBoxLayout;
class QLabel;

namespace realsense_srf::viz {

// One picture of a camera: a box that receives it or not, its name and size above, what it shows below
class CameraPane final : public QFrame {
  Q_OBJECT
 public:
  CameraPane(const char* name, QWidget* picture, QWidget* parent);  // name: a key of artifacts/lang
  [[nodiscard]] QCheckBox& box() { return *box_; }
  void add_tool(QWidget* tool);  // at the end of the line above
  void show_info(const QString& text);
  void show_legend(const QString& text);

 signals:
  void received(bool on);  // the box was clicked

 private:
  QCheckBox* box_ = nullptr;
  QHBoxLayout* head_ = nullptr;
  QLabel* info_ = nullptr;
  QLabel* legend_ = nullptr;
};

}  // namespace realsense_srf::viz

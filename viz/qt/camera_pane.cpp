#include "camera_pane.hpp"

#include <QCheckBox>
#include <QHBoxLayout>
#include <QLabel>
#include <QVBoxLayout>

#include "srf_viz/qt/translator.hpp"

namespace realsense_srf::viz {

CameraPane::CameraPane(const char* name, QWidget* picture, QWidget* parent) : QFrame(parent) {
  setObjectName("cameraPane");
  auto* column = new QVBoxLayout(this);
  column->setContentsMargins(1, 1, 1, 1);
  column->setSpacing(0);
  auto* head = new QFrame(this);
  head->setObjectName("cameraPaneHead");
  head_ = new QHBoxLayout(head);
  head_->setContentsMargins(10, 6, 10, 6);
  head_->setSpacing(8);
  box_ = new QCheckBox(head);
  connect(box_, &QCheckBox::toggled, this, &CameraPane::received);
  auto* title = srf_viz::qt::say(new QLabel(head), name);
  title->setObjectName("cameraPaneName");
  info_ = new QLabel(head);
  info_->setMinimumWidth(1);  // a long one is cut, it does not make the pane wider
  head_->addWidget(box_);
  head_->addStretch(1);
  head_->addWidget(title);
  head_->addStretch(1);
  head_->addWidget(info_);
  picture->setParent(this);
  legend_ = new QLabel(this);
  legend_->setObjectName("cameraPaneLegend");
  legend_->setWordWrap(true);
  column->addWidget(head);
  column->addWidget(picture, 1);
  column->addWidget(legend_);
}

void CameraPane::add_tool(QWidget* tool) { head_->addWidget(tool); }
void CameraPane::show_info(const QString& text) { info_->setText(text); }
void CameraPane::show_legend(const QString& text) { legend_->setText(text); }

}  // namespace realsense_srf::viz

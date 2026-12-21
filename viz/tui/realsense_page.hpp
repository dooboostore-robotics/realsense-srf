#pragma once
// RealSense 탭 (Menu): 가운데 큰 보기 = 보는 로봇의 RealSense D435 진단 값 (3 초 넘게 소식이 없으면 "데이터 없음").
#include "srf_viz/tui/menus/menu.hpp"

namespace srf_viz::core {
class DeviceStatus;
}

namespace realsense_srf::viz {

class RealSensePage final : public srf_viz::tui::Menu {
 public:
  explicit RealSensePage(const srf_viz::core::DeviceStatus& status);
  [[nodiscard]] srf_viz::tui::Lines center_lines() override;

 private:
  const srf_viz::core::DeviceStatus& status_;
};

}  // namespace realsense_srf::viz

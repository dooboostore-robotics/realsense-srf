#pragma once
// RealSense 카메라 진단 항목 → 화면 줄: 색 · 깊이 fps 와 프레임 나이 · 프레임 수 · 장치 · 토픽 · 켜진 스트림.
#include <utility>

#include "srf_engine/msgs.hpp"
#include "srf_viz/core/presentation/line.hpp"

namespace realsense_srf::viz {

class RealSenseReport {
 public:
  explicit RealSenseReport(srf_engine::msgs::DiagnosticStatus status) : status_(std::move(status)) {}
  // 첫 줄 = 이름 · 메시지 (수준 색), 그다음 값 줄들
  [[nodiscard]] srf_viz::core::Lines lines() const;

 private:
  srf_engine::msgs::DiagnosticStatus status_;
};

}  // namespace realsense_srf::viz

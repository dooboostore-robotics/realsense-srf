#pragma once

// RealSense 독의 "Depth processing" 칸 (Qt): DepthProcessorNode 가 내는 <process>/pose JSON 을 보일 글로 — web realsense.js 의 showSteps 와 같다.
//   {steps:{mask, range_filter, floor_fit, body_filter, fill_holes}, fitted, angle_deg, dz_cm, filled, frame, base_from_camera:{t:[x,y,z]}}
#include <cstdio>
#include <map>
#include <optional>
#include <string>

#include "srf_engine/util/json.hpp"
#include "srf_viz/core/i18n.hpp"

namespace realsense_srf::viz {

struct ProcessingView {
  std::map<std::string, bool> steps;  // 파라미터 키 → 켜짐
  std::string floor = "-";            // floor this frame
  bool floor_ok = true;               // false = 맞추지 못함 (경고 색)
  std::string filled = "-";           // filled this frame
  std::string camera = "-";           // camera (fitted)
};

inline std::optional<ProcessingView> parse_processing(const std::string& text) {
  const auto json = srf_engine::Json::parse(text);
  if (!json || !json->is_object()) return std::nullopt;
  const auto& p = *json;
  ProcessingView view;
  if (p["steps"].is_object())
    for (const auto& [key, on] : p["steps"].as_object()) view.steps[key] = on.as_bool();
  char buffer[160];
  if (view.steps["floor_fit"]) {
    if (p["fitted"].as_bool()) {
      view.floor = srf_viz::i18n::text("%.2f° · %+.1f cm corrected", p["angle_deg"].as_double(), p["dz_cm"].as_double());
    } else {
      view.floor = srf_viz::tr("not fitted (too few floor points, or over 5° / 4 cm: model pose kept)");
      view.floor_ok = false;
    }
  }
  if (view.steps["fill_holes"]) view.filled = std::to_string(p["filled"].as_int()) + " px";
  const auto& t = p["base_from_camera"]["t"];
  if (t.is_array() && t.as_array().size() == 3) {
    std::snprintf(buffer, sizeof(buffer), " · (%.3f, %.3f, %.3f) m", t.as_array()[0].as_double(), t.as_array()[1].as_double(),
                  t.as_array()[2].as_double());
    view.camera = p["frame"].as_string() + buffer;
  }
  return view;
}

}  // namespace realsense_srf::viz

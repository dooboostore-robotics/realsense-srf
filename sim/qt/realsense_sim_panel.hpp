#pragma once
// Qt panel for a simulated RealSense: latest colour and depth (colour-mapped 0.2 → 3.0 m), frame counters, a large view.
//   RealSenseSimUiPlugin adds one right-hand tab per simulated RealSense in the srf-simulator window (SceneWindow).
#include <QWidget>

#include <cstdint>

#include "realsense_srf/sim/simulated_realsense.hpp"
#include "srf_simulator/scene/sim_ui_plugin.hpp"

class QLabel;
class QTimer;

namespace realsense_srf::sim {

class RealSenseSimPanel final : public QWidget {
 public:
  explicit RealSenseSimPanel(SimulatedRealSense& camera, QWidget* parent = nullptr);

 private:
  void refresh();

  SimulatedRealSense& camera_;
  QLabel* color_ = nullptr;
  QLabel* depth_ = nullptr;
  QLabel* stats_ = nullptr;
  QTimer* timer_ = nullptr;
};

// Window plugin: with a camera, one tab for it; without, one tab for every SimulatedRealSense attached to the simulator
class RealSenseSimUiPlugin final : public srf_simulator::SimUiPlugin {
 public:
  explicit RealSenseSimUiPlugin(SimulatedRealSense* camera = nullptr)
      : srf_simulator::SimUiPlugin({"realsense_srf.panel", "RealSense (sim) panel", "1.0", {}}), camera_(camera) {}
  void initialize(srf_simulator::SimWindowHost& host) override;

 private:
  SimulatedRealSense* camera_;
};

}  // namespace realsense_srf::sim

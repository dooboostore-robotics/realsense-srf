#include "tui/realsense_plugin.hpp"

#include <utility>

#include "tui/realsense_page.hpp"
#include "srf_viz/core/i18n.hpp"
#include "srf_viz/core/models/diagnostics/device_status.hpp"
#include "srf_viz/tui/app.hpp"
#include "srf_viz/tui/menus/go_menu.hpp"

namespace realsense_srf::viz {

RealSenseTuiPlugin::RealSenseTuiPlugin(std::string status_name, std::string menu_key)
    : status_name_(std::move(status_name)), menu_key_(std::move(menu_key)) {}
RealSenseTuiPlugin::~RealSenseTuiPlugin() = default;

void RealSenseTuiPlugin::install(srf_viz::tui::App& app) {
  app.add_lang(REALSENSE_SRF_LANG);
  status_ = std::make_unique<srf_viz::core::DeviceStatus>(app.store(), status_name_);
  const srf_viz::core::DeviceStatus& status = *status_;
  app.navigator().route("realsense", [&status](const srf_viz::core::Params&) { return std::make_unique<RealSensePage>(status); });
  app.window().main_menu().add<srf_viz::tui::GoMenu>(menu_key_, srf_viz::i18n::tr_later("realsense-srf.common.realsense_camera"), app.window(), [&app] { return app.navigator().make("realsense"); });
}

}  // namespace realsense_srf::viz

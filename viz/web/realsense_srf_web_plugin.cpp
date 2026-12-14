#include "realsense_srf_web_plugin.hpp"

#include <cctype>
#include <cstdio>
#include <memory>

namespace realsense_srf::viz {

namespace {

std::string module_path(const std::string& status_name) {
  std::string module = "/plugins/realsense.js";
  if (status_name == "RealSense D435") return module;
  module += "?status=";
  for (const unsigned char c : status_name) {
    char escaped[4];
    std::snprintf(escaped, sizeof(escaped), "%%%02X", c);
    module += std::isalnum(c) != 0 ? std::string(1, static_cast<char>(c)) : std::string(escaped);
  }
  return module;
}

}  // namespace

RealSenseWebPlugin::RealSenseWebPlugin(const std::string& status_name)
    : VizWebPlugin({"realsense", "RealSense", module_path(status_name)}) {}

void RealSenseWebPlugin::configure(srf::viz_web::VizWebHost& host) { host.add_www(REALSENSE_SRF_VIZ_WEB_WWW); }

void register_web_plugin(srf::viz_web::VizWebPluginRegistry& registry, std::string status_name) {
  registry.add("realsense", [status_name] { return std::make_unique<RealSenseWebPlugin>(status_name); });
}

}  // namespace realsense_srf::viz

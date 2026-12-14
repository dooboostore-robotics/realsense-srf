#include "realsense_srf_web_plugin.hpp"

#include <cctype>
#include <cstdio>
#include <memory>

namespace realsense_srf::viz {

namespace {

std::string escape(const std::string& text) {
  std::string out;
  for (const unsigned char c : text) {
    char escaped[4];
    std::snprintf(escaped, sizeof(escaped), "%%%02X", c);
    out += std::isalnum(c) != 0 || c == '/' || c == '_' || c == '-' ? std::string(1, static_cast<char>(c)) : std::string(escaped);
  }
  return out;
}

std::string module_path(const RealSenseWebOptions& o) {
  const RealSenseWebOptions defaults;
  std::string query;
  const auto add = [&](const char* key, const std::string& value, const std::string& fallback) {
    if (value != fallback) query += (query.empty() ? "?" : "&") + std::string(key) + "=" + escape(value);
  };
  add("status", o.status_name, defaults.status_name);
  add("node", o.depth_processor, defaults.depth_processor);
  add("process", o.processed_topic, defaults.processed_topic);
  return "/plugins/realsense.js" + query;
}

}  // namespace

RealSenseWebPlugin::RealSenseWebPlugin(RealSenseWebOptions options)
    : VizWebPlugin({"realsense", "RealSense", module_path(options)}), options_(std::move(options)) {}

void RealSenseWebPlugin::configure(srf_viz::web::VizWebHost& host) {
  host.add_www(REALSENSE_SRF_VIZ_WEB_WWW);
  host.add_topic({options_.processed_topic + "/pose", srf_engine::net::Kind::String, srf_engine::QOS_DEFAULT});  // depth processing status
}

void register_web_plugin(srf_viz::web::VizWebPluginRegistry& registry, RealSenseWebOptions options) {
  registry.add("realsense", [options] { return std::make_unique<RealSenseWebPlugin>(options); });
}

}  // namespace realsense_srf::viz

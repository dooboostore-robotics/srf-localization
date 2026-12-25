#include "srf_localization_web_plugins.hpp"

#include <memory>
#include <string>
#include <vector>

#include "srf_engine/net/net_protocol.hpp"
#include "srf_engine/qos.hpp"
#include "srf_viz/core/i18n.hpp"

namespace srf_localization::viz {

OdometryWebPlugin::OdometryWebPlugin() : VizWebPlugin({"odometry", srf_viz::i18n::english("srf-localization.common.odometry"), "/plugins/odometry.js"}) {}

void OdometryWebPlugin::configure(srf_viz::web::VizWebHost& host) {
  host.add_www(SRF_LOCALIZATION_VIZ_WEB_WWW);
  host.add_topic({"odom", srf_engine::net::Kind::Odometry, srf_engine::QOS_SENSOR_DATA});
  host.add_topic({"odometry/filtered", srf_engine::net::Kind::Odometry, srf_engine::QOS_SENSOR_DATA});
}

void register_web_plugins(srf_viz::web::VizWebPluginRegistry& registry, const std::vector<std::string>& ids) {
  for (const auto& id : ids) {
    if (id == "odometry") registry.add(id, [] { return std::make_unique<OdometryWebPlugin>(); });
  }
}

}  // namespace srf_localization::viz

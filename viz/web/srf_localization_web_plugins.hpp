#pragma once

#include <string>
#include <vector>

#include "srf_viz/web/viz_web_plugins.hpp"

namespace srf_localization::viz {

// Display "odometry": /srf_localization.js (viz/web/front/index.ts) draws odom (wheels) and odometry/filtered (EKF) as position arrows and the
// robot's trail on the 2D/3D views. No panel. configure() adds artifacts/viz/web and relays odom and odometry/filtered.
class OdometryWebPlugin final : public srf_viz::web::VizWebPlugin {
 public:
  OdometryWebPlugin();
  void configure(srf_viz::web::VizWebHost& host) override;
};

// Adds the plugins named in ids ("odometry") — like srf_viz::web::register_web_plugins.
void register_web_plugins(srf_viz::web::VizWebPluginRegistry& registry, const std::vector<std::string>& ids);

}  // namespace srf_localization::viz

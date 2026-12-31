#include "tui/odometry_plugin.hpp"

#include "core/odometry_layer.hpp"
#include "core/odometry_model.hpp"
#include "tui/odometry_page.hpp"
#include "srf_viz/core/i18n.hpp"
#include "srf_viz/tui/app.hpp"
#include "srf_viz/tui/menus/go_menu.hpp"

namespace srf_localization::viz {

namespace core = srf_viz::core;

OdometryTuiPlugin::OdometryTuiPlugin() = default;
OdometryTuiPlugin::~OdometryTuiPlugin() = default;

void OdometryTuiPlugin::install(srf_viz::tui::App& app) {
  model_ = std::make_unique<OdometryModel>(app.topics());
  OdometryModel& model = *model_;
  app.map().add_layer<OdometryLayer>("odom", srf_viz::i18n::tr_later("srf-localization.odometry.wheel_arrow"), model.wheel_slot(), app.frames(), core::palette::kOdomFrame);
  app.map().add_layer<OdometryLayer>("odometry_filtered", srf_viz::i18n::tr_later("srf-localization.odometry.ekf_arrow"), model.filtered_slot(), app.frames(), core::palette::kStart);
  app.navigator().route("odometry", [&app, &model](const core::Params&) { return std::make_unique<OdometryPage>(model, app.map()); });
  app.window().main_menu().add<srf_viz::tui::GoMenu>("o", srf_viz::i18n::tr_later("srf-localization.odometry.odometry_odom_ekf"), app.window(), [&app] { return app.navigator().make("odometry"); });
}

}  // namespace srf_localization::viz

#pragma once
// srf-localization 주행 기록 기능 (터미널): 지도에 바퀴 · EKF 화살표 겹침, 경로 "odometry" 로 OdometryPage, 메인 메뉴 한 줄.
#include <memory>

#include "srf_viz/core/i18n.hpp"
#include "srf_viz/tui/plugin.hpp"

namespace srf_localization::viz {

class OdometryModel;

class OdometryTuiPlugin final : public srf_viz::tui::Plugin {
 public:
  OdometryTuiPlugin();
  ~OdometryTuiPlugin() override;
  [[nodiscard]] srf_viz::tui::PluginInfo info() const override { return {"odometry", srf_viz::tr("srf-localization.odometry.odometry_odom_ekf")}; }
  void install(srf_viz::tui::App& app) override;

 private:
  std::unique_ptr<OdometryModel> model_;
};

}  // namespace srf_localization::viz

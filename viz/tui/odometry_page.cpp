#include "tui/odometry_page.hpp"

#include <cmath>
#include <cstdio>
#include <numbers>

#include "core/odometry_model.hpp"
#include "srf_viz/core/i18n.hpp"
#include "srf_viz/core/map/map_scene.hpp"
#include "srf_viz/tui/menus/toggle_item.hpp"

namespace srf_localization::viz {

namespace core = srf_viz::core;
namespace tui = srf_viz::tui;

namespace {
constexpr double kTopLinear = 0.3, kTopAngular = 2.0;  // 물결의 맨 위 (실내 로봇이 빠르게 갈 때)
}

OdometryPage::OdometryPage(OdometryModel& model, core::MapScene& map) : Menu(srf_viz::i18n::tr_later("srf-localization.common.odometry"), Place::Main), model_(model) {
  for (const auto& [key, id] : {std::pair{"1", "odom"}, std::pair{"2", "odometry_filtered"}}) {
    core::Layer* layer = map.layer(id);
    if (layer == nullptr) continue;
    add<tui::ToggleItem>(key, tui::LabelFn([layer] { return srf_viz::i18n::text("srf-localization.odometry.on_the_map", layer->title().c_str()); }), [layer] { return layer->visible(); }, [layer](bool on) { layer->set_visible(on); });
  }
}

void OdometryPage::tick() {
  const auto now = model_.filtered() ? model_.filtered() : model_.wheel();
  if (!now) return;
  linear_.sample(std::abs(now->linear()));
  angular_.sample(std::abs(now->angular()));
}

tui::Lines OdometryPage::center_lines() {
  tui::Lines lines;
  const auto wheel = model_.wheel();
  const auto filtered = model_.filtered();
  lines.push_back(wheel ? tui::Line{srf_viz::i18n::text("srf-localization.odometry.wheels_odom", wheel->text().c_str()), core::Tone::Accent} : tui::Line{srf_viz::tr("srf-localization.odometry.wheels_odom_none"), core::Tone::Dim});
  lines.push_back(filtered ? tui::Line{"EKF (filtered)   " + filtered->text(), core::Tone::Info}
                           : tui::Line{srf_viz::tr("srf-localization.odometry.ekf_odometry_filtered_none_no"), core::Tone::Dim});
  if (const auto now = filtered ? filtered : wheel) {
    const auto number = [](double value, const char* unit) {
      char text[32];
      std::snprintf(text, sizeof(text), "%+.2f %s", value, unit);
      return std::string(text);
    };
    lines.push_back({""});
    lines.push_back({.text = srf_viz::tr("srf-localization.odometry.speed"), .figure = core::Wave{linear_.values(), kTopLinear}, .value = number(now->linear(), "m/s")});
    lines.push_back({.text = srf_viz::tr("srf-localization.odometry.turn"), .figure = core::Wave{angular_.values(), kTopAngular}, .value = number(now->angular(), "rad/s")});
  }
  if (const auto gap = model_.gap()) {
    lines.push_back({""});
    lines.push_back({srf_viz::i18n::text("srf-localization.common.difference_ekf_wheels_m", gap->distance, gap->yaw * 180.0 / std::numbers::pi), gap->distance > 0.5 ? core::Tone::Warn : core::Tone::Normal});
  }
  return lines;
}

}  // namespace srf_localization::viz

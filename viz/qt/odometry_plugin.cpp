#include "odometry_plugin.hpp"

#include <QDockWidget>
#include <QLabel>
#include <QTimer>

#include "core/odometry_summary.hpp"
#include "srf_viz/core/i18n.hpp"
#include "srf_viz/qt/app_overlays.hpp"
#include "srf_viz/qt/viz_model.hpp"
#include "srf_viz/qt/viz_window.hpp"

namespace srf_localization::viz {

using namespace srf_viz::qt;

OdometryPlugin::OdometryPlugin() : VizPlugin({"odometry", srf_viz::i18n::english("srf-localization.common.odometry"), "1.0", {}}) {}
OdometryPlugin::~OdometryPlugin() { shutdown(); }

void OdometryPlugin::initialize(VizHost& host) {
  if (dock_ != nullptr) return;
  host_ = &host;
  if (auto* overlays = host.app_overlays()) overlays->add_column(AppOverlays::kTrail);
  dock_ = new QDockWidget(srf_viz::i18n::english("srf-localization.common.odometry"), &host.window());
  dock_->setObjectName("odometryDock");
  dock_->setAllowedAreas(Qt::LeftDockWidgetArea | Qt::RightDockWidgetArea | Qt::BottomDockWidgetArea);
  text_ = new QLabel(dock_);
  text_->setWordWrap(true);
  text_->setMargin(8);
  text_->setAlignment(Qt::AlignTop | Qt::AlignLeft);
  dock_->setWidget(text_);
  host.add_dock(dock_, Qt::RightDockWidgetArea);

  timer_ = new QTimer(this);
  connect(timer_, &QTimer::timeout, this, &OdometryPlugin::refresh);
  timer_->start(200);
  refresh();
}

void OdometryPlugin::shutdown() {
  if (timer_ != nullptr) {
    timer_->stop();
    timer_ = nullptr;
  }
  if (dock_ != nullptr) {
    dock_->deleteLater();
    dock_ = nullptr;
  }
}

void OdometryPlugin::refresh() {
  if (dock_ == nullptr || host_ == nullptr) return;
  const auto odom = host_->model().odom();
  const auto filtered = host_->model().filtered();
  QStringList lines;
  lines << (odom ? "<b style='color:#ff5fd2'>odom</b> " + QString::fromStdString(odom_text(*odom)).toHtmlEscaped() : QObject::tr("srf-localization.odometry.odom_none"));
  lines << (filtered ? "<b style='color:#50dcff'>filtered</b> " + QString::fromStdString(odom_text(*filtered)).toHtmlEscaped()
                     : QObject::tr("srf-localization.odometry.filtered_none_no_ekf_node"));
  if (odom && filtered) {
    const auto gap = gap_text(*odom, *filtered);
    if (!gap.empty()) lines << QString::fromStdString(gap).toHtmlEscaped();
  }
  text_->setText(lines.join("<br>"));
}

}  // namespace srf_localization::viz

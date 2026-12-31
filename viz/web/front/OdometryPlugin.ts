import { t } from 'srf-viz/i18n';
import { OdometryArrows } from './OdometryArrows.ts';
import { Trail } from './Trail.ts';

export type OdometryHost = { latest(name: 'odom' | 'odometry/filtered'): SrfViz.Messages[6] | undefined } & SrfViz.Host;

/** 주행 기록 표시 (srf-localization): odom (바퀴) · odometry/filtered (EKF) 위치 · 방향 화살표, 로봇이 지나온 길 (trail). 패널은 없다 */
export class OdometryPlugin implements SrfViz.PluginDefinition {
  readonly overlays: SrfViz.Overlay[];

  constructor(host: OdometryHost) {
    const trail = new Trail(host), wheels = new OdometryArrows(host, 'odom', 'odom', '#ff5fd2'), filtered = new OdometryArrows(host, 'odometry/filtered', 'filtered', '#50dcff');
    this.overlays = [
      { key: wheels.key, topics: [wheels.topic], label: t('srf-localization.odometry.wheel_odom'), color: wheels.color },
      { key: filtered.key, topics: [filtered.topic], label: t('srf-localization.odometry.ekf_filtered'), color: filtered.color },
      { key: 'trail', topics: ['odometry/filtered'], label: t('srf-localization.odometry.trail'), color: 'linear-gradient(#1b2230 20%, #ffffff 20% 80%, #1b2230 80%)' },  // 흰 선 · 어두운 테두리
      {
        order: 46, order3d: 33,
        draw2d: (context, info) => { trail.draw(context, info); wheels.draw2d(info); filtered.draw2d(info); },
        draw3d: (context, info) => { wheels.draw3d(context, info); filtered.draw3d(context, info); },
      },
    ];
  }
}

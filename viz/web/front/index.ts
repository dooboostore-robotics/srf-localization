// 주행 기록 표시 (srf-localization): odom (바퀴) · odometry/filtered (EKF) 위치 · 방향 화살표, 로봇이 지나온 길 (trail).
import { t } from 'srf-viz/i18n';

type OdometryHost = { latest(name: string): SrfViz.Messages[6] | undefined } & SrfViz.Host;
let host: OdometryHost;
let context: CanvasRenderingContext2D, context3d: CanvasRenderingContext2D, view: SrfViz.View2d['view'], worldToScreen: SrfViz.View2d['worldToScreen'], project3d: SrfViz.View3d['project3d'];  // 지금 그리는 화면의 것

function drawOdometry() {
  const sources = [
    ['odom', 'odom', '#ff5fd2', 'odom'],
    ['odometry/filtered', 'filtered', '#50dcff', 'filtered'],
  ];
  for (const [topicName, key, color, label] of sources) {
    if (!host.settings[key]) continue;
    const message = host.latest(topicName);
    if (!message) continue;
    const frame = host.frameTransform(message.header.frame);
    if (!frame) continue;
    const point = host.transformPoint(frame, message.pose.position.x, message.pose.position.y);
    const yaw = frame.yaw + host.yawOf(message.pose.orientation);
    host.draw.arrow2d(worldToScreen(point.x, point.y), yaw, Math.max(0.35 * view.scale, 14), color, label);
  }
}

// 로봇이 지나온 길 (map 의 base_footprint, 3 cm 마다) — RViz 처럼 선 + 0.3 m 마다 방향 화살표. 1 m 넘게 튀면 (위치를 다시 잡았다 · 지도를 바꿨다) 새로 시작

const trails = new Map<string, { x: number; y: number; yaw: number }[]>();  // 그리는 로봇 (host.drawingApp) → 지나온 길 — 로봇 여럿이면 따로 쌓는다

function drawTrail() {
  const key = host.drawingApp()?.origin ?? '';
  if (!trails.has(key)) trails.set(key, []);
  const trail = trails.get(key)!;
  const pose = host.lookup('map', 'base_footprint');
  if (pose) {
    const last = trail[trail.length - 1];
    if (last && Math.hypot(pose.x - last.x, pose.y - last.y) > 1.0) trail.length = 0;
    if (!last || trail.length === 0 || Math.hypot(pose.x - last.x, pose.y - last.y) >= 0.03) trail.push({ x: pose.x, y: pose.y, yaw: pose.yaw });
    if (trail.length > 4000) trail.splice(0, trail.length - 4000);
  }
  if (!host.settings.trail || trail.length < 2) return;
  const screens = trail.map((p) => worldToScreen(p.x, p.y));
  for (const [color, width] of [['rgba(27, 34, 48, 0.8)', 4], ['#ffffff', 2]] as const) {  // 어두운 테두리 위에 흰 선 (밝은 지도·어두운 벽 둘 다에서 보이게)
    context.strokeStyle = color;
    context.lineWidth = width;
    context.beginPath();
    screens.forEach((s, i) => (i === 0 ? context.moveTo(s.x, s.y) : context.lineTo(s.x, s.y)));
    context.stroke();
  }
  let since = 0;
  for (let i = 1; i < trail.length; ++i) {
    since += Math.hypot(trail[i].x - trail[i - 1].x, trail[i].y - trail[i - 1].y);
    if (since < 0.3) continue;
    since = 0;
    host.draw.arrow2d(screens[i], trail[i].yaw, Math.max(0.12 * view.scale, 9), '#ffffff', '');
  }
}

function draw3dOdometry() {
  const sources = [
    ['odom', 'odom', '#ff5fd2', 'odom'],
    ['odometry/filtered', 'filtered', '#50dcff', 'filtered'],
  ];
  for (const [topicName, key, color, label] of sources) {
    if (!host.settings[key]) continue;
    const message = host.latest(topicName);
    if (!message) continue;
    const frame = host.frameTransform(message.header.frame);
    if (!frame) continue;
    const point = host.transformPoint(frame, message.pose.position.x, message.pose.position.y);
    const yaw = frame.yaw + host.yawOf(message.pose.orientation);
    const z = (frame.z || 0) + (message.pose.position.z || 0) + 0.05;  // 나는 로봇 (odom 의 z) 은 그 높이에
    const origin = project3d(point.x, point.y, z);
    const tip = project3d(point.x + Math.cos(yaw) * 0.35, point.y + Math.sin(yaw) * 0.35, z);
    if (!origin || !tip) continue;
    context3d.strokeStyle = color;
    context3d.lineWidth = 2;
    context3d.beginPath(); context3d.moveTo(origin.x, origin.y); context3d.lineTo(tip.x, tip.y); context3d.stroke();
    const angle = Math.atan2(tip.y - origin.y, tip.x - origin.x);
    context3d.beginPath();
    context3d.moveTo(tip.x, tip.y);
    context3d.lineTo(tip.x - Math.cos(angle - 0.4) * 7, tip.y - Math.sin(angle - 0.4) * 7);
    context3d.lineTo(tip.x - Math.cos(angle + 0.4) * 7, tip.y - Math.sin(angle + 0.4) * 7);
    context3d.closePath();
    context3d.fillStyle = color;
    context3d.fill();
    context3d.font = '11px system-ui';
    context3d.fillStyle = color;
    context3d.fillText(label, tip.x + 6, tip.y - 4);
  }
}
function odometry(viewerHost: OdometryHost) {
  host = viewerHost;
  host.addOverlay({ key: 'odom', topics: ['odom'], label: t('srf-localization.odometry.wheel_odom'), color: '#ff5fd2' });
  host.addOverlay({ key: 'filtered', topics: ['odometry/filtered'], label: t('srf-localization.odometry.ekf_filtered'), color: '#50dcff' });
  host.addOverlay({ key: 'trail', topics: ['odometry/filtered'], label: t('srf-localization.odometry.trail'), color: 'linear-gradient(#1b2230 20%, #ffffff 20% 80%, #1b2230 80%)' });  // 흰 선 · 어두운 테두리
  // drawTrail 은 trail 을 꺼도 지나온 길을 계속 모은다 (그리기만 건너뛴다)
  host.addOverlay({ order: 46, order3d: 33,
    draw2d(ctx, info) { context = ctx; ({ view, worldToScreen } = info); drawTrail(); drawOdometry(); },
    draw3d(ctx, info) { context3d = ctx; project3d = info.project3d; draw3dOdometry(); } });
}

export const plugins = { odometry };

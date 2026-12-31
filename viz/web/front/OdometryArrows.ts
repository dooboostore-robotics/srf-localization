import type { OdometryHost } from './OdometryPlugin.ts';

const LENGTH = 0.35;  // m
const LIFT = 0.05;  // m, 3D 에서 바닥에 묻히지 않게

/** 한 토픽 (nav_msgs/Odometry) 이 말하는 자리와 방향의 화살표. key = 켜고 끄기, 화살표 옆의 이름이기도 하다 */
export class OdometryArrows {
  constructor(private readonly host: OdometryHost, readonly topic: 'odom' | 'odometry/filtered', readonly key: string, readonly color: string) {}

  draw2d({ view, worldToScreen }: SrfViz.View2d) {
    const at = this.place();
    if (at) this.host.draw.arrow2d(worldToScreen(at.x, at.y), at.yaw, Math.max(LENGTH * view.scale, 14), this.color, this.key);
  }

  draw3d(context: CanvasRenderingContext2D, { project3d }: SrfViz.View3d) {
    const at = this.place();
    if (!at) return;
    const z = at.z + LIFT, origin = project3d(at.x, at.y, z), tip = project3d(at.x + Math.cos(at.yaw) * LENGTH, at.y + Math.sin(at.yaw) * LENGTH, z);
    if (!origin || !tip) return;
    context.strokeStyle = context.fillStyle = this.color;
    context.lineWidth = 2;
    context.beginPath();
    context.moveTo(origin.x, origin.y);
    context.lineTo(tip.x, tip.y);
    context.stroke();
    const angle = Math.atan2(tip.y - origin.y, tip.x - origin.x);
    context.beginPath();
    context.moveTo(tip.x, tip.y);
    context.lineTo(tip.x - Math.cos(angle - 0.4) * 7, tip.y - Math.sin(angle - 0.4) * 7);
    context.lineTo(tip.x - Math.cos(angle + 0.4) * 7, tip.y - Math.sin(angle + 0.4) * 7);
    context.closePath();
    context.fill();
    context.font = '11px system-ui';
    context.fillText(this.key, tip.x + 6, tip.y - 4);
  }

  /** 나는 로봇 (odom 의 z) 은 그 높이에. 껐거나 놓을 곳을 모르면 없다 */
  private place() {
    const { host } = this, message = host.settings[this.key] ? host.latest(this.topic) : undefined, frame = message && host.frameTransform(message.header.frame);
    if (!message || !frame) return null;
    const { position, orientation } = message.pose;
    return { ...host.transformPoint(frame, position.x, position.y), z: (frame.z || 0) + (position.z || 0), yaw: frame.yaw + host.yawOf(orientation) };
  }
}

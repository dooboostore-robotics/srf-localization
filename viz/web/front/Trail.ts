type Pose = { x: number; y: number; yaw: number };

const STEP = 0.03, JUMP = 1.0, ARROW_EVERY = 0.3;  // m
const MOST = 4000;

/**
 * 로봇이 지나온 길 (map 의 base_footprint, 3 cm 마다) — RViz 처럼 선 + 0.3 m 마다 방향 화살표. 1 m 넘게 튀면 (위치를 다시 잡았다 · 지도를 바꿨다) 새로 시작.
 * 표시를 꺼도 계속 모은다 (그리기만 건너뛴다)
 */
export class Trail {
  private readonly trails = new Map<string, Pose[]>();  // 그리는 로봇 (host.drawingApp) → 지나온 길 — 로봇 여럿이면 따로 쌓는다

  constructor(private readonly host: SrfViz.Host) {}

  draw(context: CanvasRenderingContext2D, { view, worldToScreen }: SrfViz.View2d) {
    const trail = this.gather();
    if (!this.host.settings.trail || trail.length < 2) return;
    const screens = trail.map(({ x, y }) => worldToScreen(x, y));
    for (const [color, width] of [['rgba(27, 34, 48, 0.8)', 4], ['#ffffff', 2]] as const) {  // 어두운 테두리 위에 흰 선 (밝은 지도·어두운 벽 둘 다에서 보이게)
      context.strokeStyle = color;
      context.lineWidth = width;
      context.beginPath();
      screens.forEach(({ x, y }, i) => (i === 0 ? context.moveTo(x, y) : context.lineTo(x, y)));
      context.stroke();
    }
    let since = 0;
    for (let i = 1; i < trail.length; ++i) {
      since += Math.hypot(trail[i].x - trail[i - 1].x, trail[i].y - trail[i - 1].y);
      if (since < ARROW_EVERY) continue;
      since = 0;
      this.host.draw.arrow2d(screens[i], trail[i].yaw, Math.max(0.12 * view.scale, 9), '#ffffff', '');
    }
  }

  /** 지금 그리는 로봇의 길에 지금 자리를 더한다 */
  private gather() {
    const key = this.host.drawingApp()?.origin ?? '', pose = this.host.lookup('map', 'base_footprint');
    let trail = this.trails.get(key);
    if (!trail) this.trails.set(key, (trail = []));
    if (!pose) return trail;
    const last = trail.at(-1), moved = last ? Math.hypot(pose.x - last.x, pose.y - last.y) : Infinity;
    if (moved > JUMP) trail.length = 0;
    if (moved >= STEP) trail.push({ x: pose.x, y: pose.y, yaw: pose.yaw });
    if (trail.length > MOST) trail.splice(0, trail.length - MOST);
    return trail;
  }
}

import { t } from 'srf-viz/i18n';
import type { Cloud, RealSenseHost } from './RealSenseHost.ts';

/** 풀어 둔 점: 카메라 프레임의 것 (local) 과 map 으로 옮긴 것 (world, pose 로 옮겼다) */
interface Points { local: Float32Array; rgb8: Uint8Array; count: number; world: Float32Array; pose: string }

/** 3D 탭: 카메라가 지금 보는 점 구름 (SLAM 모드와 상관없이 — RViz 의 PointCloud2 표시처럼). 받은 장마다 한 번 풀고, 카메라 프레임을 map 으로 옮겨 그린다 */
export class LivePoints implements SrfViz.Overlay {
  readonly key = 'camera_points';
  readonly topics = ['camera/depth/color/points'];
  readonly label = t('realsense-srf.realsense.camera_points_live');
  readonly tool = t('realsense-srf.realsense.points');
  readonly color = '#4fc3f7';
  readonly order = 21;
  private readonly unpacked = new WeakMap<Cloud, Points | null>();  // App 마다 마지막 장. null: 못 읽는다

  constructor(private readonly host: RealSenseHost, private readonly topic: string) {}

  draw2d() {}

  draw3d(_: CanvasRenderingContext2D, info: SrfViz.View3d) {
    const cloud = this.host.latest(this.topic), pose = cloud?.fields && this.host.frameTransform3d(cloud.header.frame);
    if (!cloud || !pose) return;
    let points = this.unpacked.get(cloud);
    if (points === undefined) this.unpacked.set(cloud, (points = this.unpack(cloud)));
    if (!points?.count) return;
    this.move(points, pose);
    // shortcut: WebGL 이 없으면 (CPU 그리기) 안 그린다 — 장마다 수만 점이라 Canvas 2D 로는 느리다
    info.drawPoints({ key: 'camera_points', xyz: points.world, color: points.rgb8, channels: 3, count: points.count, frame: { x: 0, y: 0, z: 0, yaw: 0 }, size: [14, 1.5, 4] });
  }

  private unpack({ fields, data, width, height, point_step: step, is_bigendian }: Cloud): Points | null {
    const field = (name: string) => fields.find((f) => f.name === name);
    const fx = field('x'), fy = field('y'), fz = field('z'), frgb = field('rgb'), count = width * height;
    if (!fx || !fy || !fz || !step || is_bigendian || data.length < count * step) return null;
    const view = new DataView(data.buffer, data.byteOffset, data.byteLength);
    const local = new Float32Array(count * 3), rgb8 = new Uint8Array(count * 3);
    let n = 0;
    for (let k = 0; k < count; ++k) {
      const at = k * step, x = view.getFloat32(at + fx.offset, true), y = view.getFloat32(at + fy.offset, true), z = view.getFloat32(at + fz.offset, true);
      if (!Number.isFinite(x) || !Number.isFinite(y) || !Number.isFinite(z)) continue;  // 깊이가 없는 픽셀 (NaN)
      const rgb = frgb ? view.getUint32(at + frgb.offset, true) : 0xb4b4b4;
      local.set([x, y, z], n * 3), rgb8.set([(rgb >> 16) & 255, (rgb >> 8) & 255, rgb & 255], n * 3), ++n;
    }
    return { local, rgb8, count: n, world: new Float32Array(n * 3), pose: '' };
  }

  /** 로봇 · 팔이 움직였으면 다시 옮긴다 */
  private move(points: Points, pose: NonNullable<ReturnType<SrfViz.Host['frameTransform3d']>>) {
    const text = JSON.stringify(pose);
    if (points.pose === text) return;
    points.pose = text;
    const { r, t } = pose, { local, world } = points;
    for (let i = 0; i < points.count * 3; i += 3) {
      const x = local[i], y = local[i + 1], z = local[i + 2];
      world[i] = r[0] * x + r[1] * y + r[2] * z + t[0];
      world[i + 1] = r[3] * x + r[4] * y + r[5] * z + t[1];
      world[i + 2] = r[6] * x + r[7] * y + r[8] * z + t[2];
    }
  }
}

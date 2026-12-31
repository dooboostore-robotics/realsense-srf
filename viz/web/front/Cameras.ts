import { t } from 'srf-viz/i18n';
import { AppCamera, type CameraTab } from './AppCamera.ts';
import defineRealSenseCamera, { type RealSenseCamera } from './RealSenseCamera.ts';
import { STREAMS, type RealSenseCameraSet, type Stream } from './RealSenseCameraSet.ts';
import type { Cloud, Image, RealSenseHost, RealSenseNames } from './RealSenseHost.ts';

const KIND_IMAGE = 17;
const KIND_POINT_CLOUD = 21;

/**
 * The "RealSense Camera" tab: color, depth and the colored point cloud of RealSenseNode.
 *   Color   <color> — JPEG (real camera) or rgb8/bgr8 (simulator).
 *   Depth   <process> when a DepthProcessorNode runs (aligned to color), otherwise the raw <depth>; 0.2 m blue → 3.0 m red.
 *   Points  <points> (sensor_msgs/PointCloud2, RealSenseNode parameter pointcloud).
 *           Left drag orbits, right / shift drag pans, wheel zooms, double click or "reset view" goes back to the camera's view.
 * A tab that is not shown does not decode images; opening it draws the latest frames.
 *
 * App 여럿 (로봇 여럿 · viz): 헤더에서 고른 대상 App 마다 카메라 한 벌을 따로 그린다 — 한 화면에 여러 App 의 영상이 섞여 번갈아 보이지 않게.
 * 이 화면이 따로 고르지 않는다 (로봇 App 이 없으면 카메라를 보내는 첫 App)
 */
export class Cameras implements CameraTab {
  readonly element: RealSenseCamera;
  readonly topics: Record<Stream, string[]>;
  particles = true;
  private viewed = false;
  private timer = 0;
  private readonly senders = new Set<string>();  // 카메라를 보낸 적 있는 App (꼬리표)
  private readonly cameras = new Map<string, AppCamera>();  // 꼬리표 → 한 벌
  private readonly anybody: Partial<Record<Stream, boolean>> = {};  // 어느 App 의 것이든

  constructor(private readonly host: RealSenseHost, { status, color, depth, process, points }: RealSenseNames) {
    const { window } = host;
    this.topics = { color: [color], depth: [depth, process], points: [points] };
    // Topics the robot already announces are not subscribed by subscribe alone — register them explicitly
    for (const name of [color, depth, process]) host.registerTopic({ name, kind: KIND_IMAGE, qos: 'sensor', source: 'RealSense' }).catch(() => {});
    host.registerTopic({ name: points, kind: KIND_POINT_CLOUD, qos: 'sensor', source: 'RealSense' }).catch(() => {});
    this.element = Object.assign(window.document.createElement(defineRealSenseCamera(window)) as RealSenseCamera, {
      heading: status,
      particles: (on: boolean) => { this.particles = on; for (const { set } of this.cameras.values()) set.particles = on; },
    });
    host.targetChanges.subscribe(() => this.arrange());  // 헤더에서 대상 · ★ 을 바꾸면 따라간다
    host.subscribe(color, this.route((set, image: Image) => set.color(image)), { allOrigins: true });
    host.subscribe(depth, this.route((set, image: Image) => set.depth(image, false)), { allOrigins: true });
    host.subscribe(process, this.route((set, image: Image) => set.depth(image, true)), { allOrigins: true });
    host.subscribe(points, this.route((set, cloud: Cloud) => set.points(cloud)), { kind: KIND_POINT_CLOUD, qos: 'sensor', allOrigins: true });
    this.arrange();
  }

  visible() { return this.viewed; }

  /** the tab is shown, or left: then nothing is received */
  view(on: boolean) {
    const { window } = this.host;
    this.viewed = on;
    window.clearInterval(this.timer);
    if (on) this.timer = window.setInterval(() => this.tick(), 1000);
    for (const camera of this.cameras.values()) {
      camera.receive();
      if (on) camera.set.redraw();
    }
    if (on) this.tick();
  }

  /** App 마다 끄기 (topic/unsubscribe + app) 는 게이트웨이에서 거르기만 한다 — Wi-Fi 를 아끼려면 어느 창도 안 받는 토픽은 통째로 끊는다 */
  received() {
    for (const stream of STREAMS) {
      const on = [...this.cameras.values()].some(({ receiving }) => receiving[stream]), was = this.anybody[stream];
      this.anybody[stream] = on;
      if (on || was === false) continue;  // 켜기는 App 단위 subscribe 가 이미 했다
      for (const name of this.topics[stream]) this.host.callService('topic/unsubscribe', { name }).catch(() => {});
    }
  }

  private tick() {
    this.tell();
    for (const { set } of this.cameras.values()) set.tick();
  }

  /** 보일 App = 헤더 대상 (★ 먼저) */
  private shown() {
    const targets = this.host.targets(), reference = this.host.reference();
    if (!targets.length) return [...this.senders].sort().slice(0, 1);
    return [...targets].sort((a, b) => Number(b === reference) - Number(a === reference) || a.localeCompare(b));
  }

  /** 고른 App 마다 한 벌 (고른 차례 = 이름 차례), 안 고른 App 의 벌은 없앤다 — 프레임은 그 App 의 벌로만 간다 */
  private arrange() {
    const { cameras } = this, want = this.shown();
    for (const origin of cameras.keys()) if (!want.includes(origin)) cameras.delete(origin);
    for (const origin of want) if (!cameras.has(origin)) cameras.set(origin, new AppCamera(this.host, origin, this));
    this.element.show(want.map((origin) => cameras.get(origin)!.set), this.senders.size ? t('realsense-srf.realsense_camera.the_targets_send_no_camera') : t('realsense-srf.realsense_camera.no_camera_messages'));
    this.tell();
    if (this.viewed) for (const { set } of cameras.values()) set.redraw();
  }

  /** 위 줄: 무엇을 보이는지만 (고르기는 헤더) */
  private tell() {
    const { host } = this, list = this.shown(), label = (origin: string) => host.appLabel(origin), missing = host.targets().filter((origin) => !this.senders.has(origin));
    this.element.tell(list.length ? `→ ${list.map((origin) => (origin === host.reference() ? '★ ' : '') + label(origin)).join(', ')}` : t('realsense-srf.realsense_camera.the_targets_send_no_camera'),
      missing.length ? t('realsense-srf.realsense_camera.no_camera', missing.map(label).join(', ')) : '');
  }

  private route<T>(handler: (set: RealSenseCameraSet, message: T) => void) {
    return (message: T, origin: string) => {
      if (!this.senders.has(origin)) { this.senders.add(origin); this.arrange(); }
      const own = this.cameras.get(origin);
      if (own) handler(own.set, message);
    };
  }
}

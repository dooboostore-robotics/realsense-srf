import { t } from 'srf-viz/i18n';
import { initCamera, type CameraHost } from './camera.ts';
import defineRealSense, { STEPS, STREAMS, type Pose, type RealSense } from './RealSense.ts';

// RealSense panel (realsense_srf) and the "RealSense Camera" tab (camera.ts — color · depth · point cloud):
//   camera     — the diagnostics status from RealSenseSensor: level, message, color/depth fps and frame age.
//   streams    — color · depth · point cloud on/off (RealSenseNode enable_color · enable_depth · pointcloud through params/set;
//                the state comes back in the same diagnostics status).
//   processing — when a DepthProcessorNode runs: one toggle per step through its parameters (params/set) and this
//                frame's floor correction / filled pixels from <process>/pose. Hidden until that topic arrives.
// Module URL options: ?status=<diagnostics name> · ?camera=<RealSenseNode> · ?node=<depth processor node> · ?process=<processed depth topic>
//   · ?color=<color topic> · ?depth=<raw depth topic> · ?points=<point cloud topic>
const params = new URL(import.meta.url).searchParams;
const NAME = params.get('status') || 'RealSense D435';
const NODE = params.get('node') || 'depth_processor';
const CAMERA = params.get('camera') || 'realsense';
const POSE_TOPIC = `${params.get('process') || 'camera/depth/image_rect_raw/process'}/pose` as const;

type Diagnostics = SrfViz.Messages[10];
type Results = { results?: { successful: boolean; reason?: string }[] };
/** 풀어 둔 점: 카메라 프레임의 것 (local) 과 map 으로 옮긴 것 (world, pose 로 옮겼다) */
type Live = { local: Float32Array; rgb8: Uint8Array; count: number; world: Float32Array; pose: string | null };
type RealsenseHost = {
  onTopic(name: 'diagnostics', callback: (message: Diagnostics) => void): () => void;
  onTopic(name: `${string}/pose`, callback: (message: SrfViz.Messages[2]) => void): () => void;
  latest(name: string): (SrfViz.Messages[21] & { _live?: Live | null }) | undefined;
  rpc(method: 'params/set', params: { node: string; parameters: Record<string, unknown> }): Promise<Results>;
} & CameraHost;

// 3D 탭: 카메라가 지금 보는 점 구름 (SLAM 모드와 상관없이 — RViz 의 PointCloud2 표시처럼). 받은 장마다 한 번 풀고, 카메라 프레임을 map 으로 옮겨 그린다
function drawLivePoints(host: RealsenseHost, topic: string, info: SrfViz.View3d) {
  const cloud = host.latest(topic);
  if (!cloud || !cloud.fields) return;
  const pose = host.frameTransform3d(cloud.header.frame);
  if (!pose) return;
  if (cloud._live === undefined) {
    cloud._live = null;
    const field = (name: string) => cloud.fields.find((f) => f.name === name);
    const fx = field('x'), fy = field('y'), fz = field('z'), frgb = field('rgb');
    const count = cloud.width * cloud.height, step = cloud.point_step;
    if (fx && fy && fz && step && !cloud.is_bigendian && cloud.data.length >= count * step) {
      const view = new DataView(cloud.data.buffer, cloud.data.byteOffset, cloud.data.byteLength);
      const local = new Float32Array(count * 3), rgb8 = new Uint8Array(count * 3);
      let n = 0;
      for (let k = 0; k < count; ++k) {
        const at = k * step, x = view.getFloat32(at + fx.offset, true), y = view.getFloat32(at + fy.offset, true), z = view.getFloat32(at + fz.offset, true);
        if (!Number.isFinite(x) || !Number.isFinite(y) || !Number.isFinite(z)) continue;  // 깊이가 없는 픽셀 (NaN)
        const rgb = frgb ? view.getUint32(at + frgb.offset, true) : 0xb4b4b4;
        local.set([x, y, z], n * 3), rgb8.set([(rgb >> 16) & 255, (rgb >> 8) & 255, rgb & 255], n * 3), ++n;
      }
      cloud._live = { local, rgb8, count: n, world: new Float32Array(n * 3), pose: null };
    }
  }
  const live = cloud._live;
  if (!live || !live.count) return;
  if (live.pose !== JSON.stringify(pose)) {  // 로봇 · 팔이 움직였으면 다시 옮긴다
    const { r, t } = pose, { local, world } = live;
    for (let i = 0; i < live.count * 3; i += 3) {
      const x = local[i], y = local[i + 1], z = local[i + 2];
      world[i] = r[0] * x + r[1] * y + r[2] * z + t[0];
      world[i + 1] = r[3] * x + r[4] * y + r[5] * z + t[1];
      world[i + 2] = r[6] * x + r[7] * y + r[8] * z + t[2];
    }
    live.pose = JSON.stringify(pose);
  }
  // shortcut: WebGL 이 없으면 (CPU 그리기) 안 그린다 — 장마다 수만 점이라 Canvas 2D 로는 느리다
  info.drawPoints?.({ key: 'camera_points', xyz: live.world, color: live.rgb8, channels: 3, count: live.count, frame: { x: 0, y: 0, z: 0, yaw: 0 }, size: [14, 1.5, 4] });
}

function realsense(host: RealsenseHost) {
  const pointsTopic = params.get('points') || 'camera/depth/color/points';
  host.addOverlay({ key: 'camera_points', topics: ['camera/depth/color/points'], label: t('realsense-srf.realsense.camera_points_live'), tool: t('realsense-srf.realsense.points'), color: '#4fc3f7', order: 21, draw2d() {}, draw3d: (ctx, info) => drawLivePoints(host, pointsTopic, info) });
  initCamera(host, {
    title: NAME,
    color: params.get('color') || 'camera/color/image_raw',
    depth: params.get('depth') || 'camera/depth/image_rect_raw',
    process: params.get('process') || 'camera/depth/image_rect_raw/process',
    points: params.get('points') || 'camera/depth/color/points',
  });
  const panel = document.createElement(defineRealSense(window)) as RealSense;
  panel.about = NAME;
  panel.node = CAMERA;
  panel.topic = POSE_TOPIC;
  const set = async (node: string, parameter: string, next: boolean, label: SrfViz.Said) => {
    const r = await host.rpc('params/set', { node, parameters: { [parameter]: next } })
      .catch((error): Results => ({ results: [{ successful: false, reason: error.message }] }));
    const result: Partial<NonNullable<Results['results']>[number]> = (r.results || [])[0] || {};
    host.toast?.(result.successful ? t((tr) => `${tr(label)}: ${next ? tr('realsense-srf.realsense.on') : tr('realsense-srf.realsense.off')}`) : t((tr) => `${tr(label)}: ${result.reason || tr('realsense-srf.realsense.failed')}`));
  };
  // Streams on/off: the buttons set RealSenseNode's parameters; the state shows once the next diagnostics arrive (~1 s)
  panel.toggleStream = (stream) => {
    const [key, parameter, label] = STREAMS[stream];
    return set(CAMERA, parameter, (latest?.values || []).find((entry) => entry.key === key)?.value !== 'on', label);
  };
  panel.toggleStep = (step) => {
    const [key, label] = STEPS[step];
    return set(NODE, key, !pose?.steps?.[key], label);
  };
  host.addPanel('RealSense').append(panel);

  let latest: Diagnostics['status'][number] | null = null;
  let at = 0;
  const show = () => panel.show(performance.now() - at > 3000 ? null : latest);
  host.onTopic('diagnostics', (message) => {
    for (const item of (message.status || [])) {
      if (item.name !== NAME) continue;
      latest = item;
      at = performance.now();
    }
    show();
  });
  // Depth processing (DepthProcessorNode)
  let pose: Pose | null = null;
  let received = 0;
  const showSteps = () => panel.steps(pose, performance.now() - received <= 2500);
  host.registerTopic?.({ name: POSE_TOPIC, kind: 2, qos: 'default', source: 'RealSense' }).catch(() => {});
  host.onTopic(POSE_TOPIC, (message) => {
    try { pose = JSON.parse(message.data); } catch { return; }
    received = performance.now();
    showSteps();
  });
  // 로봇 여럿: 보는 로봇의 것을 보인다 — 바꾸면 앞 로봇의 값을 지운다
  window.addEventListener('app-reference', () => { latest = null; pose = null; show(); showSteps(); });
  setInterval(() => { show(); showSteps(); }, 1000);
  show();
}

export const plugins = { realsense };

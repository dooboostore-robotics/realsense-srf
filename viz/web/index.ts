import { say, t } from 'srf-viz/i18n';
import { button, buttonRow, row, setLevel } from 'srf-viz/util';
import { initCamera, type CameraHost } from './camera.ts';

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
const STREAMS: [key: string, parameter: string, label: SrfViz.Said][] = [  // [diagnostics key, RealSenseNode parameter, label]
  ['color_enabled', 'enable_color', t('realsense-srf.common.color')],
  ['depth_enabled', 'enable_depth', t('realsense-srf.common.depth')],
  ['pointcloud', 'pointcloud', t('realsense-srf.realsense.point_cloud')],
];
const POSE_TOPIC = `${params.get('process') || 'camera/depth/image_rect_raw/process'}/pose` as const;
const LEVELS = ['ok', 'warn', 'bad'];
const STEPS: [key: string, label: SrfViz.Said, title: SrfViz.Said][] = [
  ['mask', t('realsense-srf.realsense.mask'), t('realsense-srf.realsense.drop_the_pixels_the_camera')],
  ['range_filter', t('realsense-srf.realsense.range'), t('realsense-srf.realsense.drop_depth_beyond_max_range')],
  ['floor_fit', t('realsense-srf.realsense.floor_fit'), t('realsense-srf.realsense.fit_the_floor_plane_each')],
  ['body_filter', t('realsense-srf.realsense.body'), t('realsense-srf.realsense.drop_points_inside_the_robots')],
  ['fill_holes', t('realsense-srf.realsense.fill_gaps'), t('realsense-srf.realsense.join_depth_broken_up_inside')],
];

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
  const body = host.addPanel('RealSense');
  const status = row(body, t('realsense-srf.realsense.status'));
  const color = row(body, t('realsense-srf.common.color'));
  const depth = row(body, t('realsense-srf.common.depth'));
  const frames = row(body, t('realsense-srf.common.frames'));
  const device = row(body, t('realsense-srf.common.device'));
  const topics = row(body, t('realsense-srf.common.topics'));
  for (const node of [color, depth]) node.style.fontWeight = '600';
  // Streams on/off: the buttons set RealSenseNode's parameters; the state shows once the next diagnostics arrive (~1 s)
  const streamRow = row(body, t('realsense-srf.common.streams'));
  const streamButtons = buttonRow(body);
  const streamToggles: Record<string, HTMLButtonElement> = {};
  for (const [key, param, label] of STREAMS) {
    const b = button(streamButtons, label, async () => {
      const values = new Map(((latest && latest.values) || []).map((entry) => [entry.key, entry.value]));
      const next = values.get(key) !== 'on';
      b.disabled = true;
      const r = await host.rpc('params/set', { node: CAMERA, parameters: { [param]: next } })
        .catch((error): Results => ({ results: [{ successful: false, reason: error.message }] }));
      b.disabled = false;
      const result: Partial<NonNullable<Results['results']>[number]> = (r.results || [])[0] || {};
      host.toast?.(result.successful ? t((tr) => `${tr(label)}: ${next ? tr('realsense-srf.realsense.on') : tr('realsense-srf.realsense.off')}`) : t((tr) => `${tr(label)}: ${result.reason || tr('realsense-srf.realsense.failed')}`));
    });
    say(b, t('realsense-srf.realsense.realsensenode_parameter_2', CAMERA, param), 'title');
    streamToggles[key] = b;
  }

  let latest: Diagnostics['status'][number] | null = null;
  let at = 0;
  const show = () => {
    if (!latest || performance.now() - at > 3000) {
      setLevel(status, t('realsense-srf.realsense.no_data_2', NAME));
      for (const node of [color, depth, frames, device, topics, streamRow]) setLevel(node, '-');
      return;
    }
    const values = new Map((latest.values || []).map((entry) => [entry.key, entry.value]));
    const get = (key: string) => values.get(key) ?? '-';
    const level = LEVELS[Math.min(latest.level, 2)];
    setLevel(status, latest.message || '-', level);
    setLevel(color, t('realsense-srf.common.fps_age_s', get('color_fps'), get('color_age')), Number(get('color_age')) > 2 ? 'warn' : '');
    setLevel(depth, t('realsense-srf.common.fps_age_s', get('depth_fps'), get('depth_age')), Number(get('depth_age')) > 2 ? 'warn' : '');
    setLevel(frames, t('realsense-srf.common.color_depth', get('color_frames'), get('depth_frames')));
    setLevel(device, `serial ${get('serial')} · fw ${get('firmware')}`);
    setLevel(topics, `${get('color_topic')} · ${get('depth_topic')}`);
    setLevel(streamRow, t((tr) => STREAMS.map(([key, , label]) => `${tr(label)} ${tr(get(key))}`).join(' · ')));
    for (const [key, , label] of STREAMS) say(streamToggles[key], get(key) === 'on' ? t('realsense-srf.realsense.off_3', label) : t('realsense-srf.realsense.on_3', label));
  };

  host.onTopic('diagnostics', (message) => {
    for (const item of (message.status || [])) {
      if (item.name !== NAME) continue;
      latest = item;
      at = performance.now();
    }
    show();
  });
  // 로봇 여럿: 보는 로봇의 것을 보인다 — 바꾸면 앞 로봇의 값을 지운다
  window.addEventListener('app-reference', () => { latest = null; show(); });
  setInterval(show, 1000);
  show();

  // Depth processing (DepthProcessorNode)
  const section = document.createElement('div');
  section.style.display = 'none';
  body.appendChild(section);
  const stepRows = Object.fromEntries(STEPS.map(([key, label]) => [key, row(section, label)]));
  const fitRow = row(section, t('realsense-srf.realsense.floor_this_frame'));
  const fillRow = row(section, t('realsense-srf.realsense.filled_this_frame'));
  const poseRow = row(section, t('realsense-srf.realsense.camera_fitted'));
  const buttons = buttonRow(section);
  let state: Record<string, boolean> = {};
  let received = 0;
  const toggles: Record<string, HTMLButtonElement> = {};
  for (const [key, label, title] of STEPS) {
    const b = button(buttons, label, async () => {
      b.disabled = true;
      const next = !state[key];
      const r = await host.rpc('params/set', { node: NODE, parameters: { [key]: next } })
        .catch((error): Results => ({ results: [{ successful: false, reason: error.message }] }));
      b.disabled = false;
      const result: Partial<NonNullable<Results['results']>[number]> = (r.results || [])[0] || {};
      host.toast?.(result.successful ? t((tr) => `${tr(label)}: ${next ? tr('realsense-srf.realsense.on') : tr('realsense-srf.realsense.off')}`) : t((tr) => `${tr(label)}: ${result.reason || tr('realsense-srf.realsense.failed')}`));
    });
    say(b, title, 'title');
    toggles[key] = b;
  }
  const showSteps = () => {
    const live = performance.now() - received <= 2500;
    for (const [key, label] of STEPS) {
      if (!live) setLevel(stepRows[key], '-');
      else setLevel(stepRows[key], state[key] ? t('realsense-srf.realsense.on') : t('realsense-srf.realsense.off'), state[key] ? 'ok' : 'warn');
      say(toggles[key], state[key] ? t('realsense-srf.realsense.off_3', label) : t('realsense-srf.realsense.on_3', label));
    }
    if (!live) {
      setLevel(stepRows.mask, t('realsense-srf.realsense.no_2', POSE_TOPIC));
      setLevel(fitRow, '-');
      setLevel(fillRow, '-');
    }
  };
  host.registerTopic?.({ name: POSE_TOPIC, kind: 2, qos: 'default', source: 'RealSense' }).catch(() => {});
  host.onTopic(POSE_TOPIC, (message) => {
    let p;
    try { p = JSON.parse(message.data); } catch { return; }
    received = performance.now();
    section.style.display = '';
    state = p.steps || {};
    if (!state.floor_fit) setLevel(fitRow, '-');
    else if (p.fitted) setLevel(fitRow, t('realsense-srf.realsense.cm_corrected', Number(p.angle_deg).toFixed(2), (Number(p.dz_cm) >= 0 ? '+' : '') + Number(p.dz_cm).toFixed(1)), 'ok');
    else setLevel(fitRow, t('realsense-srf.common.not_fitted_too_few_floor'), 'warn');
    setLevel(fillRow, state.fill_holes ? `${Number(p.filled || 0)} px` : '-');
    const at: number[] = (p.base_from_camera && p.base_from_camera.t) || [];
    setLevel(poseRow, at.length === 3 ? `${p.frame} · (${at.map((v) => Number(v).toFixed(3)).join(', ')}) m` : '-');
    showSteps();
  });
  window.addEventListener('app-reference', () => { received = 0; state = {}; section.style.display = 'none'; showSteps(); });
  setInterval(showSteps, 1000);
}

export const plugins = { realsense };

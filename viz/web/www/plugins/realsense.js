import { button, buttonRow, row, setLevel } from './util.js';
import { initCamera } from './realsense_camera.js';

// RealSense panel (realsense_srf) and the "Camera" tab (realsense_camera.js — color · depth · point cloud):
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
const STREAMS = [  // [diagnostics key, RealSenseNode parameter, label]
  ['color_enabled', 'enable_color', 'color'],
  ['depth_enabled', 'enable_depth', 'depth'],
  ['pointcloud', 'pointcloud', 'point cloud'],
];
const POSE_TOPIC = `${params.get('process') || 'camera/depth/image_rect_raw/process'}/pose`;
const LEVELS = ['ok', 'warn', 'bad'];
const STEPS = [
  ['mask', 'mask', 'Drop the pixels the camera sees of the robot itself (e.g. its gripper)'],
  ['range_filter', 'range', 'Drop depth beyond max_range_m'],
  ['floor_fit', 'floor fit', 'Fit the floor plane each frame and correct the camera pose (up to 5° and 4 cm)'],
  ['body_filter', 'body', "Drop points inside the robot's body box"],
  ['fill_holes', 'fill gaps', 'Join depth broken up inside one object (transparent plastic, glare); keeps object-to-floor jumps'],
];

export function init(host) {
  initCamera(host, {
    title: NAME,
    color: params.get('color') || 'camera/color/image_raw',
    depth: params.get('depth') || 'camera/depth/image_rect_raw',
    process: params.get('process') || 'camera/depth/image_rect_raw/process',
    points: params.get('points') || 'camera/depth/color/points',
  });
  const body = host.addPanel('RealSense');
  const status = row(body, 'status');
  const color = row(body, 'color');
  const depth = row(body, 'depth');
  const frames = row(body, 'frames');
  const device = row(body, 'device');
  const topics = row(body, 'topics');
  for (const node of [color, depth]) node.style.fontWeight = '600';
  // Streams on/off: the buttons set RealSenseNode's parameters; the state shows once the next diagnostics arrive (~1 s)
  const streamRow = row(body, 'streams');
  const streamButtons = buttonRow(body);
  const streamToggles = {};
  for (const [key, param, label] of STREAMS) {
    const b = button(streamButtons, label, async () => {
      const values = new Map(((latest && latest.values) || []).map((entry) => [entry.key, entry.value]));
      const next = values.get(key) !== 'on';
      b.disabled = true;
      const r = await host.rpc('params/set', { node: CAMERA, parameters: { [param]: next } })
        .catch((error) => ({ results: [{ successful: false, reason: error.message }] }));
      b.disabled = false;
      const result = (r.results || [])[0] || {};
      host.toast?.(result.successful ? `${label}: ${next ? 'on' : 'off'}` : `${label}: ${result.reason || 'failed'}`);
    });
    b.title = `RealSenseNode (${CAMERA}) parameter ${param}`;
    streamToggles[key] = b;
  }

  let latest = null;
  let at = 0;
  const show = () => {
    if (!latest || performance.now() - at > 3000) {
      setLevel(status, `no data (${NAME})`);
      for (const node of [color, depth, frames, device, topics, streamRow]) setLevel(node, '-');
      return;
    }
    const values = new Map((latest.values || []).map((entry) => [entry.key, entry.value]));
    const get = (key) => values.get(key) ?? '-';
    const level = LEVELS[Math.min(latest.level, 2)];
    setLevel(status, latest.message || '-', level);
    setLevel(color, `${get('color_fps')} fps · age ${get('color_age')} s`, Number(get('color_age')) > 2 ? 'warn' : '');
    setLevel(depth, `${get('depth_fps')} fps · age ${get('depth_age')} s`, Number(get('depth_age')) > 2 ? 'warn' : '');
    setLevel(frames, `color ${get('color_frames')} · depth ${get('depth_frames')}`);
    setLevel(device, `serial ${get('serial')} · fw ${get('firmware')}`);
    setLevel(topics, `${get('color_topic')} · ${get('depth_topic')}`);
    setLevel(streamRow, STREAMS.map(([key, , label]) => `${label} ${get(key)}`).join(' · '));
    for (const [key, , label] of STREAMS) streamToggles[key].textContent = `${label} ${get(key) === 'on' ? 'off' : 'on'}`;
  };

  host.onTopic('diagnostics', (message) => {
    for (const item of (message.status || [])) {
      if (item.name !== NAME) continue;
      latest = item;
      at = performance.now();
    }
    show();
  });
  setInterval(show, 1000);
  show();

  // Depth processing (DepthProcessorNode)
  const section = document.createElement('div');
  section.style.display = 'none';
  body.appendChild(section);
  const stepRows = Object.fromEntries(STEPS.map(([key, label]) => [key, row(section, label)]));
  const fitRow = row(section, 'floor this frame');
  const fillRow = row(section, 'filled this frame');
  const poseRow = row(section, 'camera (fitted)');
  const buttons = buttonRow(section);
  let state = {};
  let received = 0;
  const toggles = {};
  for (const [key, label, title] of STEPS) {
    const b = button(buttons, label, async () => {
      b.disabled = true;
      const next = !state[key];
      const r = await host.rpc('params/set', { node: NODE, parameters: { [key]: next } })
        .catch((error) => ({ results: [{ successful: false, reason: error.message }] }));
      b.disabled = false;
      const result = (r.results || [])[0] || {};
      host.toast?.(result.successful ? `${label}: ${next ? 'on' : 'off'}` : `${label}: ${result.reason || 'failed'}`);
    });
    b.title = title;
    toggles[key] = b;
  }
  const showSteps = () => {
    const live = performance.now() - received <= 2500;
    for (const [key, label] of STEPS) {
      if (!live) setLevel(stepRows[key], '-');
      else setLevel(stepRows[key], state[key] ? 'on' : 'off', state[key] ? 'ok' : 'warn');
      toggles[key].textContent = `${label} ${state[key] ? 'off' : 'on'}`;
    }
    if (!live) {
      setLevel(stepRows.mask, `- (no ${POSE_TOPIC})`);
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
    else if (p.fitted) setLevel(fitRow, `${Number(p.angle_deg).toFixed(2)}° · ${Number(p.dz_cm) >= 0 ? '+' : ''}${Number(p.dz_cm).toFixed(1)} cm corrected`, 'ok');
    else setLevel(fitRow, 'not fitted (too few floor points, or over 5° / 4 cm — model pose kept)', 'warn');
    setLevel(fillRow, state.fill_holes ? `${Number(p.filled || 0)} px` : '-');
    const t = (p.base_from_camera && p.base_from_camera.t) || [];
    setLevel(poseRow, t.length === 3 ? `${p.frame} · (${t.map((v) => Number(v).toFixed(3)).join(', ')}) m` : '-');
    showSteps();
  });
  setInterval(showSteps, 1000);
}

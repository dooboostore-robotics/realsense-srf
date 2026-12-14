import { row, setLevel } from './util.js';

// RealSense panel (realsense_srf): the camera's diagnostics status from RealSenseSensor — level, message,
// color/depth fps and frame age. Reads only the diagnostics topic. Status name: ?status=<name> on the module URL.
const NAME = new URL(import.meta.url).searchParams.get('status') || 'RealSense D435';
const LEVELS = ['ok', 'warn', 'bad'];

export function init(host) {
  const body = host.addPanel('RealSense');
  const status = row(body, 'status');
  const color = row(body, 'color');
  const depth = row(body, 'depth');
  const frames = row(body, 'frames');
  const device = row(body, 'device');
  const topics = row(body, 'topics');
  for (const node of [color, depth]) node.style.fontWeight = '600';

  let latest = null;
  let at = 0;
  const show = () => {
    if (!latest || performance.now() - at > 3000) {
      setLevel(status, `no data (${NAME})`);
      for (const node of [color, depth, frames, device, topics]) setLevel(node, '-');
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
}

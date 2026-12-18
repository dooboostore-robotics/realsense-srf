import { element } from './util.js';

// RealSense camera view (the "Camera" tab): color, depth and the colored point cloud of RealSenseNode.
//   Color   <color> — JPEG (real camera) or rgb8/bgr8 (simulator).
//   Depth   <process> when a DepthProcessorNode runs (aligned to color), otherwise the raw <depth>; 0.2 m blue → 3.0 m red.
//   Points  <points> (sensor_msgs/PointCloud2, RealSenseNode parameter pointcloud) — the pane shows only while clouds arrive.
//           Left drag orbits, right / shift drag pans, wheel zooms, double click or "reset view" goes back to the camera's view.
// A tab that is not shown does not decode images (it only counts fps); opening it draws the latest frames.

const KIND_IMAGE = 17;
const KIND_POINT_CLOUD = 21;

const STYLE = `
.rs-camera { position: absolute; inset: 0; box-sizing: border-box; padding-top: 44px; display: flex; flex-direction: column; background: #0b0f15; min-height: 0; }
.rs-camera-toolbar { display: flex; align-items: center; gap: 16px; padding: 8px 12px; border-bottom: 1px solid #263041; background: #121821; color: #cdd6e4; font-size: 12px; flex: none; }
.rs-camera-toolbar .title { font-weight: 600; color: #e8eef8; }
.rs-camera-toolbar .stat { color: #8e9bb0; white-space: nowrap; }
.rs-camera-toolbar .stat b { color: #cdd6e4; font-weight: 500; }
.rs-camera-toolbar .ok { color: #54d18c; }
.rs-camera-toolbar .warn { color: #f0c060; }
.rs-camera-toolbar .bad { color: #ff6b6b; }
.rs-camera-grid { flex: 1; display: grid; grid-template-columns: repeat(auto-fit, minmax(300px, 1fr)); gap: 8px; padding: 8px; min-height: 0; }
.rs-camera-pane { display: flex; flex-direction: column; min-width: 0; min-height: 0; background: #121821; border: 1px solid #263041; border-radius: 6px; overflow: hidden; }
.rs-camera-head { display: flex; align-items: center; justify-content: space-between; gap: 8px; padding: 6px 10px; border-bottom: 1px solid #263041; font-size: 12px; }
.rs-camera-head .name { color: #e8eef8; font-weight: 600; white-space: nowrap; }
.rs-camera-head .tools { display: flex; align-items: center; gap: 8px; min-width: 0; }
.rs-camera-head .info { color: #8e9bb0; font-variant-numeric: tabular-nums; white-space: nowrap; overflow: hidden; text-overflow: ellipsis; min-width: 0; }
.rs-camera-head button { font-size: 11px; padding: 2px 8px; white-space: nowrap; flex: none; }
.rs-camera-stage { flex: 1; min-height: 0; display: flex; align-items: center; justify-content: center; position: relative; background: #000; }
.rs-camera-canvas { width: 100%; height: 100%; object-fit: contain; display: block; }
.rs-camera-canvas.orbit { cursor: grab; touch-action: none; }
.rs-camera-empty { position: absolute; inset: 0; display: flex; align-items: center; justify-content: center; color: #667286; font-size: 13px; text-align: center; padding: 12px; }
.rs-camera-legend { padding: 4px 10px; border-top: 1px solid #263041; color: #7e8ca3; font-size: 11px; flex: none; }
@media (max-width: 900px) { .rs-camera-grid { grid-template-columns: 1fr; } }
`;

// 0.2 m (blue) … 3.0 m (red), 256 colors
const DEPTH_LUT = new Uint8Array(256 * 3);
for (let i = 0; i < 256; ++i) {
  const t = i / 255;
  const clamp = (v) => Math.max(0, Math.min(1, v));
  DEPTH_LUT[i * 3] = Math.round(clamp(1.5 - Math.abs(4 * t - 3)) * 255);
  DEPTH_LUT[i * 3 + 1] = Math.round(clamp(1.5 - Math.abs(4 * t - 2)) * 255);
  DEPTH_LUT[i * 3 + 2] = Math.round(clamp(1.5 - Math.abs(4 * t - 1)) * 255);
}

function installStyle() {
  if (document.getElementById('rs-camera-style')) return;
  const style = document.createElement('style');
  style.id = 'rs-camera-style';
  style.textContent = STYLE;
  document.head.append(style);
}

// One pane: header (name · size), image, legend (what it shows and how) — all three panes look the same
function makePane(parent, name, legendText) {
  const pane = element('div', 'rs-camera-pane');
  const head = element('div', 'rs-camera-head');
  const info = element('div', 'info', 'waiting');
  head.append(element('div', 'name', name), info);
  const stage = element('div', 'rs-camera-stage');
  const canvas = document.createElement('canvas');
  canvas.className = 'rs-camera-canvas';
  const empty = element('div', 'rs-camera-empty', 'no image');
  stage.append(canvas, empty);
  const legend = element('div', 'rs-camera-legend', legendText);
  pane.append(head, stage, legend);
  parent.append(pane);
  return { pane, head, info, canvas, context: canvas.getContext('2d'), empty, legend };
}

// topics: { title, color, depth, process, points }
export function initCamera(host, topics) {
  installStyle();
  const source = 'RealSense';
  // Topics the robot already announces are not subscribed by onTopic alone — register them explicitly
  for (const name of [topics.color, topics.depth, topics.process]) host.registerTopic?.({ name, kind: KIND_IMAGE, qos: 'sensor', source }).catch(() => {});
  host.registerTopic?.({ name: topics.points, kind: KIND_POINT_CLOUD, qos: 'sensor', source }).catch(() => {});

  const view = host.addView({ id: 'camera', title: 'Camera' });
  const root = element('div', 'rs-camera');
  const toolbar = element('div', 'rs-camera-toolbar');
  // 구독 체크 (이 게이트웨이가 로봇에서 받을지): 켜고 끄는 것 (카메라가 내는지) 은 RealSense 패널 (enable_color · enable_depth · pointcloud) 에서
  const subscribeStat = (label, ...names) => {
    const stat = document.createElement('label');
    stat.className = 'stat';
    stat.title = `subscribe ${names.join(' · ')} (uncheck = unsubscribe at the gateway; the camera keeps publishing)`;
    const box = document.createElement('input');
    box.type = 'checkbox';
    const text = document.createElement('span');
    stat.append(box, document.createTextNode(` ${label} `), text);
    box.addEventListener('change', () => {
      for (const name of names) (box.checked ? host.subscribeTopic : host.unsubscribeTopic)?.(name).catch(() => {});
    });
    // 게이트웨이가 아는 상태로 (체크 중이면 건드리지 않는다)
    stat.update = (frames) => {
      if (document.activeElement !== box) box.checked = !names.every((name) => host.topicInfo?.(name)?.subscribed === false);
      text.innerHTML = box.checked ? `<b>${fpsText(frames)}</b>` : '';
    };
    return stat;
  };
  const colorStat = subscribeStat('color', topics.color);
  const depthStat = subscribeStat('depth', topics.depth, topics.process);
  const pointsStat = subscribeStat('points', topics.points);
  const linkStat = element('div', 'stat', 'waiting');
  const particleLabel = document.createElement('label');
  particleLabel.className = 'stat';
  const particles = document.createElement('input');
  particles.type = 'checkbox';
  particles.checked = true;
  particleLabel.title = 'Draw every other depth pixel (2x2) — easier to read holes';
  particleLabel.append(particles, document.createTextNode(' particles'));
  const titleNode = element('div', 'title', topics.title);
  toolbar.append(titleNode, colorStat, depthStat, pointsStat, linkStat, particleLabel);
  // 로봇 여럿: 보는 로봇의 카메라를 보인다 (화면 안 로봇 상자에서 고른다) — 제목에 그 로봇 이름
  const showRobot = () => { const focus = host.focusRobot?.(); titleNode.textContent = focus ? `${topics.title} · ${host.robotLabel(focus)}` : topics.title; };
  window.addEventListener('robot-focus', showRobot);
  showRobot();
  const grid = element('div', 'rs-camera-grid');
  root.append(toolbar, grid);
  view.panel.append(root);

  const legendRaw = `depth: 0.2 m (blue) → 3.0 m (red) · raw depth sensor view (${topics.depth})`;
  const legendAligned = `depth: 0.2 m (blue) → 3.0 m (red) · processed depth aligned to color (${topics.process})`;
  const color = makePane(grid, 'Color', `color: ${topics.color}`);
  const depth = makePane(grid, 'Depth', legendRaw);
  const points = makePane(grid, 'Point Cloud', `${topics.points} · left drag orbit · right / shift drag pan · wheel zoom · double click = reset view`);
  points.pane.style.display = 'none';  // shown once clouds arrive

  const visible = () => view.panel.classList.contains('active');
  const fpsText = (v) => (v > 0 ? `${v} fps` : '-');
  const setLink = (text, level = '') => {
    linkStat.textContent = text;
    linkStat.className = `stat ${level}`;
  };
  let colorFrames = 0, depthFrames = 0, lastColor = 0, lastDepth = 0;
  const pending = {};  // frames that arrive while the previous one still decodes are dropped

  const sizeInfo = (target, w, h, bytes) => {
    target.empty.style.display = 'none';
    target.info.textContent = `${w}×${h} · ${(bytes / 1024).toFixed(0)} KB`;
  };
  const fit = (target, w, h) => {
    if (target.canvas.width !== w || target.canvas.height !== h) target.canvas.width = w, target.canvas.height = h;
  };

  function drawRgb(message, target) {
    if (message.encoding !== 'rgb8' && message.encoding !== 'bgr8') return false;
    const { width, height, data } = message;
    fit(target, width, height);
    const image = target.context.createImageData(width, height);
    const step = message.step || width * 3, bgr = message.encoding === 'bgr8';
    for (let y = 0; y < height; ++y)
      for (let x = 0; x < width; ++x) {
        const s = y * step + x * 3, t = (y * width + x) * 4;
        image.data[t] = data[s + (bgr ? 2 : 0)];
        image.data[t + 1] = data[s + 1];
        image.data[t + 2] = data[s + (bgr ? 0 : 2)];
        image.data[t + 3] = 255;
      }
    target.context.putImageData(image, 0, 0);
    sizeInfo(target, width, height, data.length);
    return true;
  }

  function drawJpeg(message, target, label) {
    if (pending[label]) return;
    pending[label] = true;
    createImageBitmap(new Blob([message.data], { type: 'image/jpeg' })).then((bitmap) => {
      fit(target, message.width, message.height);
      target.context.drawImage(bitmap, 0, 0, message.width, message.height);
      bitmap.close();
      sizeInfo(target, message.width, message.height, message.data.length);
    }).catch(() => { target.info.textContent = 'JPEG decode failed'; }).finally(() => { pending[label] = false; });
  }

  function drawColor(message) {
    if (!message || !message.data) return void (color.info.textContent = 'waiting');
    if (message.encoding === 'jpeg') drawJpeg(message, color, 'color');
    else if (!drawRgb(message, color)) color.info.textContent = `unsupported ${message.encoding}`;
  }

  function drawDepth(message) {
    if (message && message.data && message.encoding === '16UC1;zlib') {  // depth is zlib-compressed on the wire (srf topic_codec)
      new Response(new Blob([message.data]).stream().pipeThrough(new DecompressionStream('deflate'))).arrayBuffer()
        .then((raw) => drawDepth({ ...message, encoding: '16UC1', data: new Uint8Array(raw) }))
        .catch(() => { depth.info.textContent = 'depth decompress failed'; });
      return;
    }
    if (!message || !message.data || message.encoding !== '16UC1') {
      depth.info.textContent = message ? `unsupported ${message.encoding}` : 'waiting';
      return;
    }
    const { width, height, data } = message;
    fit(depth, width, height);
    const image = depth.context.createImageData(width, height);
    for (let i = 0; i < width * height; ++i) {
      const out = i * 4;
      image.data[out + 3] = 255;
      if (particles.checked && (((i % width) & 1) !== 0 || (((i / width) | 0) & 1) !== 0)) continue;  // 2x2 sample = particle
      const mm = data[i * 2] | (data[i * 2 + 1] << 8);
      if (mm === 0) continue;  // no return = black
      const c = Math.round(Math.max(0, Math.min(1, (mm / 1000 - 0.2) / 2.8)) * 255) * 3;
      image.data[out] = DEPTH_LUT[c], image.data[out + 1] = DEPTH_LUT[c + 1], image.data[out + 2] = DEPTH_LUT[c + 2];
    }
    depth.context.putImageData(image, 0, 0);
    sizeInfo(depth, width, height, data.length);
  }

  // ---- point cloud: points in the depth optical frame (x right · y down · z forward), orbited by a virtual camera ----
  const HOME = 0.6;  // orbit center: 0.6 m in front of the camera
  const orbit = { yaw: 0, pitch: 0, distance: HOME, center: [0, 0, HOME] };
  const cloud = { xyz: null, rgb: null, count: 0, received: 0, frames: 0, frame: '' };
  const pointsOn = () => performance.now() - cloud.received < 2500;
  points.canvas.width = 640;
  points.canvas.height = 360;
  points.canvas.classList.add('orbit');
  const resetView = document.createElement('button');
  resetView.textContent = 'reset view';
  resetView.title = "Back to the camera's own view (same as the color image)";
  const tools = element('div', 'tools');
  points.info.replaceWith(tools);
  tools.append(points.info, resetView);

  function parseCloud(message) {
    const field = (name) => message.fields.find((f) => f.name === name);
    const fx = field('x'), fy = field('y'), fz = field('z'), frgb = field('rgb');
    const count = message.width * message.height, step = message.point_step;
    if (!fx || !fy || !fz || !step || message.data.length < count * step) return false;
    const v = new DataView(message.data.buffer, message.data.byteOffset, message.data.byteLength);
    const little = !message.is_bigendian;
    if (!cloud.xyz || cloud.xyz.length < count * 3) cloud.xyz = new Float32Array(count * 3), cloud.rgb = new Uint32Array(count);
    for (let i = 0, at = 0; i < count; ++i, at += step) {
      cloud.xyz[i * 3] = v.getFloat32(at + fx.offset, little);
      cloud.xyz[i * 3 + 1] = v.getFloat32(at + fy.offset, little);
      cloud.xyz[i * 3 + 2] = v.getFloat32(at + fz.offset, little);
      cloud.rgb[i] = frgb ? v.getUint32(at + frgb.offset, little) : 0xcdd6e4;
    }
    cloud.count = count;
    cloud.frame = message.header.frame;
    return true;
  }

  // CPU projection with a z-buffer (a few ms for ~80k points); WebGL if clouds get much larger
  function drawCloud() {
    const width = points.canvas.width, height = points.canvas.height;
    const image = points.context.createImageData(width, height);
    const px = image.data;
    for (let i = 3; i < px.length; i += 4) px[i] = 255;
    const zbuf = new Float32Array(width * height).fill(Infinity);
    const cy = Math.cos(orbit.yaw), sy = Math.sin(orbit.yaw), cp = Math.cos(orbit.pitch), sp = Math.sin(orbit.pitch);
    const focal = width * 0.71;  // about 70° like the color camera
    const [ox, oy, oz] = orbit.center;
    for (let i = 0; i < cloud.count; ++i) {
      const x0 = cloud.xyz[i * 3] - ox, y0 = cloud.xyz[i * 3 + 1] - oy, z0 = cloud.xyz[i * 3 + 2] - oz;
      const x1 = cy * x0 + sy * z0, z1 = -sy * x0 + cy * z0;  // yaw around the vertical (y) axis
      const y2 = cp * y0 - sp * z1, z2 = sp * y0 + cp * z1;   // pitch around x
      const z = z2 + orbit.distance;
      if (z <= 0.02) continue;
      const u = Math.round(focal * x1 / z + width / 2), w = Math.round(focal * y2 / z + height / 2);
      if (u < 0 || w < 0 || u >= width - 1 || w >= height - 1) continue;
      const c = cloud.rgb[i];
      for (let k = 0; k < 4; ++k) {  // 2x2 point
        const at = (w + (k >> 1)) * width + u + (k & 1);
        if (z >= zbuf[at]) continue;
        zbuf[at] = z;
        px[at * 4] = (c >> 16) & 255, px[at * 4 + 1] = (c >> 8) & 255, px[at * 4 + 2] = c & 255;
      }
    }
    points.context.putImageData(image, 0, 0);
    points.empty.style.display = cloud.count ? 'none' : '';
    points.info.textContent = `${cloud.count.toLocaleString()} points · ${cloud.frame}`;
  }

  let dragging = null;
  points.canvas.addEventListener('contextmenu', (event) => event.preventDefault());
  points.canvas.addEventListener('pointerdown', (event) => {
    dragging = { x: event.clientX, y: event.clientY, pan: event.button === 2 || event.shiftKey };
    points.canvas.setPointerCapture(event.pointerId);
  });
  points.canvas.addEventListener('pointermove', (event) => {
    if (!dragging) return;
    const dx = event.clientX - dragging.x, dy = event.clientY - dragging.y;
    if (dragging.pan) {  // screen right / down in cloud coordinates (inverse of drawCloud's rotation): the scene follows the hand
      const cy = Math.cos(orbit.yaw), sy = Math.sin(orbit.yaw), cp = Math.cos(orbit.pitch), sp = Math.sin(orbit.pitch);
      const right = [cy, 0, sy], down = [sy * sp, cp, -cy * sp];
      const scale = orbit.distance / (points.canvas.width * 0.71) * (points.canvas.width / points.canvas.clientWidth);
      for (let k = 0; k < 3; ++k) orbit.center[k] -= (right[k] * dx + down[k] * dy) * scale;
    } else {
      orbit.yaw += dx * 0.01;
      orbit.pitch = Math.max(-1.5, Math.min(1.5, orbit.pitch - dy * 0.01));
    }
    dragging.x = event.clientX, dragging.y = event.clientY;
    if (cloud.count) drawCloud();
  });
  points.canvas.addEventListener('pointerup', () => { dragging = null; });
  points.canvas.addEventListener('wheel', (event) => {
    event.preventDefault();
    orbit.distance = Math.max(0.05, Math.min(10, orbit.distance * Math.exp(event.deltaY * 0.001)));
    if (cloud.count) drawCloud();
  }, { passive: false });
  const resetOrbit = () => {
    Object.assign(orbit, { yaw: 0, pitch: 0, distance: HOME, center: [0, 0, HOME] });
    if (cloud.count) drawCloud();
  };
  points.canvas.addEventListener('dblclick', resetOrbit);
  resetView.addEventListener('click', resetOrbit);

  // ---- topics ----
  let lastAligned = 0;
  const alignedFresh = () => performance.now() - lastAligned < 1000;
  const onDepth = (aligned) => (message) => {
    if (aligned) lastAligned = performance.now();
    else if (alignedFresh()) return;  // while processed depth arrives the raw one is neither drawn nor counted
    depth.legend.textContent = aligned ? legendAligned : legendRaw;
    depthFrames += 1;
    lastDepth = performance.now();
    if (visible()) drawDepth(message);
  };
  host.onTopic(topics.color, (message) => {
    colorFrames += 1;
    lastColor = performance.now();
    if (visible()) drawColor(message);
  });
  host.onTopic(topics.depth, onDepth(false));
  host.onTopic(topics.process, onDepth(true));
  host.onTopic(topics.points, (message) => {
    cloud.received = performance.now();
    cloud.frames += 1;
    points.pane.style.display = '';
    if (visible() && !dragging && parseCloud(message)) drawCloud();
  }, { kind: KIND_POINT_CLOUD, qos: 'sensor' });
  view.tab.addEventListener('click', () => {  // opening the tab draws the latest frames right away
    if (host.latest(topics.color)) drawColor(host.latest(topics.color));
    const d = host.latest(alignedFresh() ? topics.process : topics.depth);
    if (d) drawDepth(d);
    const c = host.latest(topics.points);
    if (c && pointsOn() && parseCloud(c)) drawCloud();
  });

  setInterval(() => {
    colorStat.update(colorFrames);
    depthStat.update(depthFrames);
    points.pane.style.display = pointsOn() ? '' : 'none';  // turning pointcloud off closes the pane
    pointsStat.update(cloud.frames);
    colorFrames = 0, depthFrames = 0, cloud.frames = 0;
    const now = performance.now();
    if (!lastColor && !lastDepth) setLink('no camera messages', 'warn');
    else if (now - Math.max(lastColor, lastDepth) > 2500) setLink('stalled', 'bad');
    else setLink('streaming', 'ok');
  }, 1000);
}

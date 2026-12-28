import { say, t } from 'srf-viz/i18n';
import { element } from 'srf-viz/util';

// RealSense camera view (the "RealSense Camera" tab): color, depth and the colored point cloud of RealSenseNode.
//   Color   <color> — JPEG (real camera) or rgb8/bgr8 (simulator).
//   Depth   <process> when a DepthProcessorNode runs (aligned to color), otherwise the raw <depth>; 0.2 m blue → 3.0 m red.
//   Points  <points> (sensor_msgs/PointCloud2, RealSenseNode parameter pointcloud) — the pane shows only while clouds arrive.
//           Left drag orbits, right / shift drag pans, wheel zooms, double click or "reset view" goes back to the camera's view.
// A tab that is not shown does not decode images (it only counts fps); opening it draws the latest frames.

const KIND_IMAGE = 17;
const KIND_POINT_CLOUD = 21;

const STYLE = `
.rs-camera { position: absolute; inset: 0; box-sizing: border-box; display: flex; flex-direction: column; background: #0b0f15; min-height: 0; }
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
.rs-camera-apps { display: flex; align-items: center; gap: 10px; flex-wrap: wrap; }
.rs-camera-apps label { display: inline-flex; align-items: center; gap: 4px; color: #cdd6e4; cursor: pointer; white-space: nowrap; }
.rs-camera-apps .none { color: #667286; }
.rs-camera-sets { flex: 1; min-height: 0; overflow: auto; display: flex; flex-direction: column; gap: 6px; padding-bottom: 8px; }
.rs-camera-set { display: flex; flex-direction: column; min-height: 320px; flex: 1; border-bottom: 1px solid #263041; }
.rs-camera-set-head { display: flex; align-items: center; gap: 12px; padding: 6px 12px 0; color: #e8eef8; font-size: 12px; font-weight: 600; }
.rs-camera-set-head .stat { font-weight: 400; color: #8e9bb0; }
.rs-camera-set-head label { display: inline-flex; align-items: center; gap: 4px; cursor: pointer; }
.rs-camera-set .rs-camera-grid { flex: 1; }
@media (max-width: 900px) { .rs-camera-grid { grid-template-columns: 1fr; } }
`;

// 0.2 m (blue) … 3.0 m (red), 256 colors
const DEPTH_LUT = new Uint8Array(256 * 3);
for (let i = 0; i < 256; ++i) {
  const t = i / 255;
  const clamp = (v: number) => Math.max(0, Math.min(1, v));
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

type Image = SrfViz.Messages[17];
type Cloud = SrfViz.Messages[21];
type Pane = ReturnType<typeof makePane>;
type Stream = 'color' | 'depth' | 'points';
export type CameraHost = {
  onTopic(name: string, callback: (cloud: Cloud, origin?: string) => void, options: { kind: typeof KIND_POINT_CLOUD; qos: string; allOrigins: true }): () => void;
  onTopic(name: string, callback: (image: Image, origin?: string) => void, options: { allOrigins: true }): () => void;
  subscribeTopic(name: string): Promise<unknown>;
  unsubscribeTopic(name: string): Promise<unknown>;
  addView(options: SrfViz.ViewOptions): SrfViz.View & { tab: HTMLElement };
} & SrfViz.Host;

// One pane: header (name · size), image, legend (what it shows and how) — all three panes look the same
function makePane(parent: ParentNode, name: SrfViz.Said, legendText: SrfViz.Said) {
  const pane = element('div', 'rs-camera-pane');
  const head = element('div', 'rs-camera-head');
  const info = element('div', 'info', t('realsense-srf.realsense_camera.waiting'));
  head.append(element('div', 'name', name), info);
  const stage = element('div', 'rs-camera-stage');
  const canvas = document.createElement('canvas');
  canvas.className = 'rs-camera-canvas';
  const empty = element('div', 'rs-camera-empty', t('realsense-srf.realsense_camera.no_image'));
  stage.append(canvas, empty);
  const legend = element('div', 'rs-camera-legend', legendText);
  pane.append(head, stage, legend);
  parent.append(pane);
  return { pane, head, info, canvas, context: canvas.getContext('2d')!, empty, legend };
}

// App 여럿 (로봇 여럿 · viz): 헤더에서 고른 대상 App 마다 카메라 한 벌 (Color · Depth · Point Cloud) 을 따로 그린다 —
//   한 화면에 여러 App 의 영상이 섞여 번갈아 보이지 않게. 이 화면이 따로 고르지 않는다 (로봇 App 이 없으면 카메라를 보내는 첫 App)
export function initCamera(host: CameraHost, topics: { title: string; color: string; depth: string; process: string; points: string }) {
  installStyle();
  const source = 'RealSense';
  // Topics the robot already announces are not subscribed by onTopic alone — register them explicitly
  for (const name of [topics.color, topics.depth, topics.process]) host.registerTopic?.({ name, kind: KIND_IMAGE, qos: 'sensor', source }).catch(() => {});
  host.registerTopic?.({ name: topics.points, kind: KIND_POINT_CLOUD, qos: 'sensor', source }).catch(() => {});

  const view = host.addView({ id: 'camera', title: t('realsense-srf.common.realsense_camera'), apps: 'none' });  // 보일 App = 헤더 대상
  const root = element('div', 'rs-camera');
  const toolbar = element('div', 'rs-camera-toolbar');
  const fpsText = (v: number) => (v > 0 ? `${v} fps` : '-');
  // 구독 체크 (이 게이트웨이가 로봇에서 받을지): 켜고 끄는 것 (카메라가 내는지) 은 RealSense 패널 (enable_color · enable_depth · pointcloud) 에서
  const subscribeStat = (label: SrfViz.Said, ...names: string[]) => {
    const stat = Object.assign(document.createElement('label'), { update() {} });
    stat.className = 'stat';
    say(stat, t('realsense-srf.realsense_camera.subscribe_unchecked_not_received_here', names.join(' · ')), 'title');
    const box = document.createElement('input');
    box.type = 'checkbox';
    stat.append(box, ' ', element('span', '', label));
    box.addEventListener('change', () => {
      for (const name of names) (box.checked ? host.subscribeTopic : host.unsubscribeTopic)?.(name).catch(() => {});
    });
    stat.update = () => { if (document.activeElement !== box) box.checked = !names.every((name) => host.topicInfo?.(name)?.subscribed === false); };
    return stat;
  };
  const colorStat = subscribeStat(t('realsense-srf.common.color'), topics.color);
  const depthStat = subscribeStat(t('realsense-srf.common.depth'), topics.depth, topics.process);
  const pointsStat = subscribeStat(t('realsense-srf.realsense_camera.points'), topics.points);
  const particleLabel = document.createElement('label');
  particleLabel.className = 'stat';
  const particles = document.createElement('input');
  particles.type = 'checkbox';
  particles.checked = true;
  say(particleLabel, t('realsense-srf.realsense_camera.draws_every_other_depth_pixel'), 'title');
  particleLabel.append(particles, say(document.createElement('span'), t((tr) => ` ${tr('realsense-srf.realsense_camera.particles')}`)));
  const apps = element('div', 'rs-camera-apps');
  toolbar.append(element('div', 'title', topics.title), apps, particleLabel);  // 구독은 창마다 (Color · Depth · Point Cloud 머리의 체크)
  const sets = element('div', 'rs-camera-sets');
  root.append(toolbar, sets);
  view.panel.append(root);
  const visible = () => view.panel.classList.contains('active');

  // ---- 보일 App = 헤더 대상 중 카메라를 보내는 것 (★ 먼저) ----
  const senders = new Set<string>();  // 카메라를 보낸 적 있는 App (꼬리표)
  const nameOf = (origin: string) => (host.apps?.() || []).find((app) => app.origin === origin)?.name || origin;
  const shown = () => {
    const targets = host.targets?.() || [];
    const reference = host.reference?.();
    if (!targets.length) return [...senders].sort().slice(0, 1);
    return [...targets].sort((a, b) => Number(b === reference) - Number(a === reference) || a.localeCompare(b));
  };
  let appsSignature = '';
  const renderApps = () => {  // 위 줄: 무엇을 보이는지만 (고르기는 헤더)
    const list = shown();
    const missing = (host.targets?.() || []).filter((origin) => !senders.has(origin));
    const signature = list.join('|') + '/' + missing.join('|');
    if (signature === appsSignature) return;
    appsSignature = signature;
    apps.replaceChildren(element('span', '', list.length ? `→ ${list.map((origin) => (origin === host.reference?.() ? '★ ' : '') + (host.appLabel ? host.appLabel(origin) : origin)).join(', ')}` : t('realsense-srf.realsense_camera.the_targets_send_no_camera')));
    if (missing.length) apps.append(element('span', 'none', t('realsense-srf.realsense_camera.no_camera', missing.map((origin) => (host.appLabel ? host.appLabel(origin) : origin)).join(', '))));
  };

  // ---- App 한 벌: Color · Depth · Point Cloud ----
  const legendRaw = t('realsense-srf.realsense_camera.depth_0_2_m_blue', topics.depth);
  const legendAligned = t('realsense-srf.realsense_camera.depth_0_2_m_blue_2', topics.process);
  const camSets = new Map<string, ReturnType<typeof makeSet>>();  // 꼬리표 → 한 벌
  // App 마다 끄기 (topic/unsubscribe + app) 는 게이트웨이에서 거르기만 한다 — Wi-Fi 를 아끼려면 어느 창도 안 받는 토픽은 통째로 끊는다
  const globalOn: Partial<Record<Stream, boolean>> = {};
  function syncGlobal() {
    for (const [key, names] of [['color', [topics.color]], ['depth', [topics.depth, topics.process]], ['points', [topics.points]]] as const) {
      const on = [...camSets.values()].some((set) => set.wants(key));
      if (globalOn[key] === on || on) { globalOn[key] = on; continue; }  // 켜기는 App 단위 subscribe 가 이미 했다
      globalOn[key] = false;
      for (const name of names) host.rpc('topic/unsubscribe', { name }).catch(() => {});
    }
  }
  new MutationObserver(() => { for (const set of camSets.values()) set.applySubs(); }).observe(view.panel, { attributes: true, attributeFilter: ['class'] });  // 탭이 보이고 숨을 때 구독을 켜고 끈다
  // 벌 머리의 체크 = 이 로봇 카메라 보기. 끄면 한 줄로 접고 그 App 의 카메라 토픽 구독도 끊는다 (영상이 무겁다). App 이름으로 기억
  //   주소의 cameraoff=App 이름들 · cameraoff.<App 이름>=끈 창들 (color · depth · points)
  const camerasOff = new Set(host.router.getSearchParams().getAll('cameraoff'));
  const cameraTopics = [topics.color, topics.depth, topics.process, topics.points];
  const subscribeApp = (name: string, on: boolean) => {
    for (const topic of cameraTopics) host.rpc(on ? 'topic/subscribe' : 'topic/unsubscribe', { name: topic, app: name }).catch(() => {});
  };
  function makeSet(origin: string) {
    const block = element('div', 'rs-camera-set');
    const head = element('div', 'rs-camera-set-head');
    const linkStat = element('span', 'stat', t('realsense-srf.realsense_camera.waiting'));
    const rateStat = element('span', 'stat', '');
    const appName = nameOf(origin);
    const showLabel = document.createElement('label');
    const showBox = document.createElement('input');
    showBox.type = 'checkbox';
    showBox.checked = !camerasOff.has(appName);
    say(showLabel, t('realsense-srf.realsense_camera.show_the_camera_of_this'), 'title');
    showLabel.append(showBox, document.createTextNode(` ${host.appLabel ? host.appLabel(origin) : origin}`));
    head.append(showLabel, linkStat, rateStat);
    const grid = element('div', 'rs-camera-grid');
    block.append(head, grid);
    const applyShown = () => {
      grid.style.display = showBox.checked ? '' : 'none';
      block.style.minHeight = showBox.checked ? '' : '0';
      block.style.flex = showBox.checked ? '' : 'none';
      rateStat.style.display = showBox.checked ? '' : 'none';
    };
    showBox.addEventListener('change', () => {
      if (showBox.checked) camerasOff.delete(appName); else camerasOff.add(appName);
      host.router.replaceUpsertSearchParam({ cameraoff: [...camerasOff] });
      applySubs();
      applyShown();
      if (showBox.checked) redraw();
    });
    applyShown();
    const color = makePane(grid, t('realsense-srf.realsense_camera.color'), t('realsense-srf.realsense_camera.color_2', topics.color));
    const depth = makePane(grid, t('realsense-srf.realsense_camera.depth'), legendRaw);
    const points = makePane(grid, t('realsense-srf.realsense_camera.point_cloud'), t('realsense-srf.realsense_camera.left_drag_orbit_right_or', topics.points));
    // 창마다 구독 체크 (이 App 의 그 토픽만 게이트웨이에서 받는다/끊는다). 탭이 안 보이거나 위 로봇 체크를 끄면 다 끊는다 — 영상은 Wi-Fi 로 무겁다
    const paneTopics: [Pane, Stream, string[]][] = [[color, 'color', [topics.color]], [depth, 'depth', [topics.depth, topics.process]], [points, 'points', [topics.points]]];
    const paneBoxes = {} as Record<Stream, HTMLInputElement>;
    for (const [target, key, names] of paneTopics) {
      const box = document.createElement('input');
      box.type = 'checkbox';
      box.checked = !host.router.getSearchParams().getAll('cameraoff.' + appName).includes(key);
      say(box, t('realsense-srf.realsense_camera.subscribe_off_not_received_from', names.join(' · ')), 'title');
      box.addEventListener('change', () => {
        const off = new Set(host.router.getSearchParams().getAll('cameraoff.' + appName));
        if (box.checked) off.delete(key); else off.add(key);
        host.router.replaceUpsertSearchParam({ ['cameraoff.' + appName]: [...off] });
        applySubs();
      });
      target.head.prepend(box);
      paneBoxes[key] = box;
    }
    const subscribed: Partial<Record<Stream, boolean>> = {};
    function applySubs() {
      for (const [, key, names] of paneTopics) {
        const on = visible() && showBox.checked && paneBoxes[key].checked;
        if (subscribed[key] === on) continue;
        subscribed[key] = on;
        for (const name of names) host.rpc(on ? 'topic/subscribe' : 'topic/unsubscribe', { name, app: appName }).catch(() => {});
      }
      syncGlobal();
    }
    setTimeout(applySubs, 0);
    const state = { colorFrames: 0, depthFrames: 0, lastColor: 0, lastDepth: 0, lastAligned: 0, pending: {} as Record<string, boolean>, last: {} as { color?: Image; depth?: Image; points?: Cloud } };

    const sizeInfo = (target: Pane, w: number, h: number, bytes: number) => {
      target.empty.style.display = 'none';
      target.info.textContent = `${w}×${h} · ${(bytes / 1024).toFixed(0)} KB`;
    };
    const fit = (target: Pane, w: number, h: number) => {
      if (target.canvas.width !== w || target.canvas.height !== h) target.canvas.width = w, target.canvas.height = h;
    };
    function drawRgb(message: Image, target: Pane) {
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
    function drawJpeg(message: Image, target: Pane, label: string) {
      if (state.pending[label]) return;
      state.pending[label] = true;
      createImageBitmap(new Blob([message.data], { type: 'image/jpeg' })).then((bitmap) => {
        fit(target, message.width, message.height);
        target.context.drawImage(bitmap, 0, 0, message.width, message.height);
        bitmap.close();
        sizeInfo(target, message.width, message.height, message.data.length);
      }).catch(() => { say(target.info, t('realsense-srf.realsense_camera.cannot_read_the_jpeg')); }).finally(() => { state.pending[label] = false; });
    }
    function drawColor(message: Image) {
      if (!message || !message.data) return void (say(color.info, t('realsense-srf.realsense_camera.waiting')));
      if (message.encoding === 'jpeg') drawJpeg(message, color, 'color');
      else if (!drawRgb(message, color)) say(color.info, t('realsense-srf.realsense_camera.cannot_show', message.encoding));
    }
    function drawDepth(message: Image) {
      if (message && message.data && message.encoding === '16UC1;zlib') {  // depth is zlib-compressed on the wire (srf topic_codec)
        new Response(new Blob([message.data]).stream().pipeThrough(new DecompressionStream('deflate'))).arrayBuffer()
          .then((raw) => drawDepth({ ...message, encoding: '16UC1', data: new Uint8Array(raw) }))
          .catch(() => { say(depth.info, t('realsense-srf.realsense_camera.cannot_unpack_the_depth')); });
        return;
      }
      if (!message || !message.data || message.encoding !== '16UC1') {
        say(depth.info, message ? t('realsense-srf.realsense_camera.cannot_show', message.encoding) : t('realsense-srf.realsense_camera.waiting'));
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
    const HOME = 0.6;
    const orbit = { yaw: 0, pitch: 0, distance: HOME, center: [0, 0, HOME] };
    const cloud = { xyz: null! as Float32Array, rgb: null! as Uint32Array, count: 0, received: 0, frames: 0, frame: '' };
    const pointsOn = () => performance.now() - cloud.received < 2500;
    points.canvas.width = 640;
    points.canvas.height = 360;
    points.canvas.classList.add('orbit');
    const resetView = document.createElement('button');
    say(resetView, t('realsense-srf.realsense_camera.reset_view'));
    say(resetView, t('realsense-srf.realsense_camera.back_to_the_cameras_own'), 'title');
    const tools = element('div', 'tools');
    points.info.replaceWith(tools);
    tools.append(points.info, resetView);
    function parseCloud(message: Cloud) {
      const field = (name: string) => message.fields.find((f) => f.name === name);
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
    function drawCloud() {  // CPU projection with a z-buffer (a few ms for ~80k points)
      const width = points.canvas.width, height = points.canvas.height;
      const image = points.context.createImageData(width, height);
      const px = image.data;
      for (let i = 3; i < px.length; i += 4) px[i] = 255;
      const zbuf = new Float32Array(width * height).fill(Infinity);
      const cy = Math.cos(orbit.yaw), sy = Math.sin(orbit.yaw), cp = Math.cos(orbit.pitch), sp = Math.sin(orbit.pitch);
      const focal = width * 0.71;
      const [ox, oy, oz] = orbit.center;
      for (let i = 0; i < cloud.count; ++i) {
        const x0 = cloud.xyz[i * 3] - ox, y0 = cloud.xyz[i * 3 + 1] - oy, z0 = cloud.xyz[i * 3 + 2] - oz;
        const x1 = cy * x0 + sy * z0, z1 = -sy * x0 + cy * z0;
        const y2 = cp * y0 - sp * z1, z2 = sp * y0 + cp * z1;
        const z = z2 + orbit.distance;
        if (z <= 0.02) continue;
        const u = Math.round(focal * x1 / z + width / 2), w = Math.round(focal * y2 / z + height / 2);
        if (u < 0 || w < 0 || u >= width - 1 || w >= height - 1) continue;
        const c = cloud.rgb[i];
        for (let k = 0; k < 4; ++k) {
          const at = (w + (k >> 1)) * width + u + (k & 1);
          if (z >= zbuf[at]) continue;
          zbuf[at] = z;
          px[at * 4] = (c >> 16) & 255, px[at * 4 + 1] = (c >> 8) & 255, px[at * 4 + 2] = c & 255;
        }
      }
      points.context.putImageData(image, 0, 0);
      points.empty.style.display = cloud.count ? 'none' : '';
      say(points.info, t('realsense-srf.realsense_camera.points_2', cloud.count.toLocaleString(), cloud.frame));
    }
    let dragging: { x: number; y: number; pan: boolean } | null = null;
    points.canvas.addEventListener('contextmenu', (event) => event.preventDefault());
    points.canvas.addEventListener('pointerdown', (event) => {
      dragging = { x: event.clientX, y: event.clientY, pan: event.button === 2 || event.shiftKey };
      points.canvas.setPointerCapture(event.pointerId);
    });
    points.canvas.addEventListener('pointermove', (event) => {
      if (!dragging) return;
      const dx = event.clientX - dragging.x, dy = event.clientY - dragging.y;
      if (dragging.pan) {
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

    const alignedFresh = () => performance.now() - state.lastAligned < 1000;
    const setApi = {
      block,
      color(message: Image) {
        if (!showBox.checked) return;
        state.colorFrames += 1;
        state.lastColor = performance.now();
        state.last.color = message;
        if (visible()) drawColor(message);
      },
      depth(message: Image, aligned: boolean) {
        if (!showBox.checked) return;
        if (aligned) state.lastAligned = performance.now();
        else if (alignedFresh()) return;  // while processed depth arrives the raw one is neither drawn nor counted
        say(depth.legend, aligned ? legendAligned : legendRaw);
        state.depthFrames += 1;
        state.lastDepth = performance.now();
        state.last.depth = message;
        if (visible()) drawDepth(message);
      },
      points(message: Cloud) {
        if (!showBox.checked) return;
        cloud.received = performance.now();
        cloud.frames += 1;
        state.last.points = message;
        points.pane.style.display = '';
        if (visible() && !dragging && parseCloud(message)) drawCloud();
      },
      redraw,
    };
    function redraw() {  // opening the tab draws the latest frames right away
      if (!showBox.checked) return;
      if (state.last.color) drawColor(state.last.color);
      if (state.last.depth) drawDepth(state.last.depth);
      if (state.last.points && parseCloud(state.last.points)) drawCloud();
    }
    return {
      ...setApi,
      applySubs,
      wants: (key: Stream) => subscribed[key] === true,
      tick() {
        say(rateStat, t('realsense-srf.realsense_camera.color_depth_points', fpsText(state.colorFrames), fpsText(state.depthFrames), fpsText(cloud.frames)));
        state.colorFrames = 0, state.depthFrames = 0, cloud.frames = 0;
        const now = performance.now();
        const set = (text: SrfViz.Said, level: string) => { say(linkStat, text); linkStat.className = `stat ${level}`; };
        if (!showBox.checked) set(t('realsense-srf.realsense_camera.hidden_not_received'), 'warn');
        else if (!state.lastColor && !state.lastDepth) set(t('realsense-srf.realsense_camera.no_camera_messages'), 'warn');
        else if (now - Math.max(state.lastColor, state.lastDepth) > 2500) set(t('realsense-srf.realsense_camera.stalled'), 'bad');
        else set(t('realsense-srf.realsense_camera.streaming'), 'ok');
      },
    };
  }

  // 고른 App 마다 한 벌 (고른 차례 = 이름 차례), 안 고른 App 의 벌은 없앤다 — 프레임은 그 App 의 벌로만 간다
  function syncSets() {
    const want = shown();
    for (const [origin, set] of camSets) if (!want.includes(origin)) { set.block.remove(); camSets.delete(origin); }
    for (const origin of want) {
      if (!camSets.has(origin)) camSets.set(origin, makeSet(origin));
      sets.append(camSets.get(origin)!.block);  // 이름 차례로 다시 놓는다
    }
    if (!want.length) sets.replaceChildren(element('div', 'rs-camera-empty', senders.size ? t('realsense-srf.realsense_camera.the_targets_send_no_camera') : t('realsense-srf.realsense_camera.no_camera_messages')));
    else sets.querySelector(':scope > .rs-camera-empty')?.remove();
    renderApps();
    if (visible()) for (const set of camSets.values()) set.redraw();
  }
  window.addEventListener('app-targets', syncSets);  // 헤더에서 대상 · ★ 을 바꾸면 따라간다
  const route = <T>(handler: (set: ReturnType<typeof makeSet>, message: T) => void) => (message: T, origin = '') => {
    if (!senders.has(origin)) { senders.add(origin); syncSets(); }
    const set = camSets.get(origin);
    if (set) handler(set, message);
  };
  host.onTopic(topics.color, route((set, message: Image) => set.color(message)), { allOrigins: true });
  host.onTopic(topics.depth, route((set, message: Image) => set.depth(message, false)), { allOrigins: true });
  host.onTopic(topics.process, route((set, message: Image) => set.depth(message, true)), { allOrigins: true });
  host.onTopic(topics.points, route((set, message: Cloud) => set.points(message)), { kind: KIND_POINT_CLOUD, qos: 'sensor', allOrigins: true });
  view.tab.addEventListener('click', () => { for (const set of camSets.values()) set.redraw(); });
  syncSets();

  setInterval(() => {
    colorStat.update();
    depthStat.update();
    pointsStat.update();
    renderApps();
    for (const set of camSets.values()) set.tick();
  }, 1000);
}

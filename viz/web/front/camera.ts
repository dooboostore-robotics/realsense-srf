import { t } from 'srf-viz/i18n';
import defineRealSenseCamera, { type RealSenseBaseHardware } from './RealSenseBaseHardware.ts';
import defineRealSenseCameraSet, { STREAMS, type Cloud, type Image, type RealSenseCameraSet, type Stream } from './RealSenseCameraSet.ts';

// RealSense camera view (the "RealSense Camera" tab): color, depth and the colored point cloud of RealSenseNode.
//   Color   <color> — JPEG (real camera) or rgb8/bgr8 (simulator).
//   Depth   <process> when a DepthProcessorNode runs (aligned to color), otherwise the raw <depth>; 0.2 m blue → 3.0 m red.
//   Points  <points> (sensor_msgs/PointCloud2, RealSenseNode parameter pointcloud).
//           Left drag orbits, right / shift drag pans, wheel zooms, double click or "reset view" goes back to the camera's view.
// A tab that is not shown does not decode images (it only counts fps); opening it draws the latest frames.

const KIND_IMAGE = 17;
const KIND_POINT_CLOUD = 21;

export type CameraHost = {
  onTopic(name: string, callback: (cloud: Cloud, origin?: string) => void, options: { kind: typeof KIND_POINT_CLOUD; qos: string; allOrigins: true }): () => void;
  onTopic(name: string, callback: (image: Image, origin?: string) => void, options: { allOrigins: true }): () => void;
  addView(options: SrfViz.ViewOptions): SrfViz.View & { tab: HTMLElement };
} & SrfViz.Host;

// App 여럿 (로봇 여럿 · viz): 헤더에서 고른 대상 App 마다 카메라 한 벌 (Color · Depth · Point Cloud) 을 따로 그린다 —
//   한 화면에 여러 App 의 영상이 섞여 번갈아 보이지 않게. 이 화면이 따로 고르지 않는다 (로봇 App 이 없으면 카메라를 보내는 첫 App)
export function initCamera(host: CameraHost, topics: { title: string; color: string; depth: string; process: string; points: string }) {
  const source = 'RealSense';
  const names: Record<Stream, string[]> = { color: [topics.color], depth: [topics.depth, topics.process], points: [topics.points] };
  // Topics the robot already announces are not subscribed by onTopic alone — register them explicitly
  for (const name of [...names.color, ...names.depth]) host.registerTopic?.({ name, kind: KIND_IMAGE, qos: 'sensor', source }).catch(() => {});
  host.registerTopic?.({ name: topics.points, kind: KIND_POINT_CLOUD, qos: 'sensor', source }).catch(() => {});

  const view = host.addView({ id: 'camera', title: t('realsense-srf.common.realsense_camera'), apps: 'none' });  // 보일 App = 헤더 대상
  const visible = () => view.panel.classList.contains('active');
  const tab = document.createElement(defineRealSenseCamera(window)) as RealSenseBaseHardware;
  let particles = true;
  tab.heading = topics.title;
  tab.particles = (on) => { particles = on; for (const { set } of camSets.values()) set.particles = on; };
  view.panel.append(tab);

  // ---- 보일 App = 헤더 대상 중 카메라를 보내는 것 (★ 먼저) ----
  const senders = new Set<string>();  // 카메라를 보낸 적 있는 App (꼬리표)
  const nameOf = (origin: string) => (host.apps?.() || []).find((app) => app.origin === origin)?.name || origin;
  const labelOf = (origin: string) => (host.appLabel ? host.appLabel(origin) : origin);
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
    tab.tell(list.length ? `→ ${list.map((origin) => (origin === host.reference?.() ? '★ ' : '') + labelOf(origin)).join(', ')}` : t('realsense-srf.realsense_camera.the_targets_send_no_camera'),
      missing.length ? t('realsense-srf.realsense_camera.no_camera', missing.map(labelOf).join(', ')) : '');
  };

  // ---- App 한 벌: Color · Depth · Point Cloud ----
  // applySubs: 이 App 의 토픽을 게이트웨이에서 받는다/끊는다. 탭이 안 보이거나 위 로봇 체크를 끄면 다 끊는다 — 영상은 Wi-Fi 로 무겁다
  const camSets = new Map<string, { set: RealSenseCameraSet; subscribed: Partial<Record<Stream, boolean>>; applySubs(): void }>();  // 꼬리표 → 한 벌
  // App 마다 끄기 (topic/unsubscribe + app) 는 게이트웨이에서 거르기만 한다 — Wi-Fi 를 아끼려면 어느 창도 안 받는 토픽은 통째로 끊는다
  const globalOn: Partial<Record<Stream, boolean>> = {};
  function syncGlobal() {
    for (const key of STREAMS) {
      const on = [...camSets.values()].some(({ subscribed }) => subscribed[key] === true);
      if (globalOn[key] === on || on) { globalOn[key] = on; continue; }  // 켜기는 App 단위 subscribe 가 이미 했다
      globalOn[key] = false;
      for (const name of names[key]) host.rpc('topic/unsubscribe', { name }).catch(() => {});
    }
  }
  new MutationObserver(() => { for (const { applySubs } of camSets.values()) applySubs(); }).observe(view.panel, { attributes: true, attributeFilter: ['class'] });  // 탭이 보이고 숨을 때 구독을 켜고 끈다
  // 벌 머리의 체크 = 이 로봇 카메라 보기. 끄면 한 줄로 접고 그 App 의 카메라 토픽 구독도 끊는다 (영상이 무겁다). App 이름으로 기억
  //   주소의 cameraoff=App 이름들 · cameraoff.<App 이름>=끈 창들 (color · depth · points)
  const camerasOff = new Set(host.router.getSearchParams().getAll('cameraoff'));
  function makeSet(origin: string) {
    const app = nameOf(origin), key = 'cameraoff.' + app, off = host.router.getSearchParams().getAll(key);
    const set = document.createElement(defineRealSenseCameraSet(window)) as RealSenseCameraSet;
    set.label = labelOf(origin);
    set.topics = names;
    set.on = !camerasOff.has(app);
    set.streams = { color: !off.includes('color'), depth: !off.includes('depth'), points: !off.includes('points') };
    set.particles = particles;
    set.visible = visible;
    set.changed = (which) => {
      if (which === 'on') {
        if (set.on) camerasOff.delete(app); else camerasOff.add(app);
        host.router.replaceUpsertSearchParam({ cameraoff: [...camerasOff] });
      } else {
        const now = new Set(host.router.getSearchParams().getAll(key));
        if (set.streams[which]) now.delete(which); else now.add(which);
        host.router.replaceUpsertSearchParam({ [key]: [...now] });
      }
      applySubs();
    };
    const subscribed: Partial<Record<Stream, boolean>> = {};
    function applySubs() {
      for (const stream of STREAMS) {
        const on = visible() && set.on && set.streams[stream];
        if (subscribed[stream] === on) continue;
        subscribed[stream] = on;
        for (const name of names[stream]) host.rpc(on ? 'topic/subscribe' : 'topic/unsubscribe', { name, app }).catch(() => {});
      }
      syncGlobal();
    }
    setTimeout(applySubs, 0);
    return { set, subscribed, applySubs };
  }

  // 고른 App 마다 한 벌 (고른 차례 = 이름 차례), 안 고른 App 의 벌은 없앤다 — 프레임은 그 App 의 벌로만 간다
  function syncSets() {
    const want = shown();
    for (const origin of camSets.keys()) if (!want.includes(origin)) camSets.delete(origin);
    for (const origin of want) if (!camSets.has(origin)) camSets.set(origin, makeSet(origin));
    tab.show(want.map((origin) => camSets.get(origin)!.set), senders.size ? t('realsense-srf.realsense_camera.the_targets_send_no_camera') : t('realsense-srf.realsense_camera.no_camera_messages'));
    renderApps();
    if (visible()) for (const { set } of camSets.values()) set.redraw();
  }
  window.addEventListener('app-targets', syncSets);  // 헤더에서 대상 · ★ 을 바꾸면 따라간다
  const route = <T>(handler: (set: RealSenseCameraSet, message: T) => void) => (message: T, origin = '') => {
    if (!senders.has(origin)) { senders.add(origin); syncSets(); }
    const own = camSets.get(origin);
    if (own) handler(own.set, message);
  };
  host.onTopic(topics.color, route((set, message: Image) => set.color(message)), { allOrigins: true });
  host.onTopic(topics.depth, route((set, message: Image) => set.depth(message, false)), { allOrigins: true });
  host.onTopic(topics.process, route((set, message: Image) => set.depth(message, true)), { allOrigins: true });
  host.onTopic(topics.points, route((set, message: Cloud) => set.points(message)), { kind: KIND_POINT_CLOUD, qos: 'sensor', allOrigins: true });
  view.tab.addEventListener('click', () => { for (const { set } of camSets.values()) set.redraw(); });
  syncSets();

  setInterval(() => {
    renderApps();
    for (const { set } of camSets.values()) set.tick();
  }, 1000);
}

// <srf-realsense-camera-set>: the camera of one App: color, depth and point cloud side by side, each with its own on and off.
// camera.ts hands over the pictures and receives only what is wanted here (changed). Put in another place of the page it draws its last pictures again
import { elementDefine, eventChangeDelegateLight, eventClickDelegateLight, eventContextmenu, eventDblclick, eventPointerdown, eventPointermove, eventPointerup, eventWheel, onConnectedAfter, onConnectedBody } from '@dooboostore/simple-web-component';
import { say, t } from 'srf-viz/i18n';

export type Image = SrfViz.Messages[17];
export type Cloud = SrfViz.Messages[21];
export type Stream = 'color' | 'depth' | 'points';
export const STREAMS: readonly Stream[] = ['color', 'depth', 'points'];

export interface RealSenseCameraSet extends HTMLElement {
  /** All of these are set before the element is on the page */
  label: string;
  /** stream → its topics, for the texts. depth: the raw one, then the processed one */
  topics: Record<Stream, string[]>;
  /** is the camera of this App shown, and which of its streams are received. The boxes change them */
  on: boolean;
  streams: Record<Stream, boolean>;
  /** a box was clicked: on or streams is new */
  changed(which: 'on' | Stream): void;
  /** can the tab be seen? Pictures are not drawn otherwise, only counted */
  visible(): boolean;
  /** draws every other depth pixel */
  particles: boolean;
  color(message: Image): void;
  depth(message: Image, aligned: boolean): void;
  points(message: Cloud): void;
  /** the latest pictures again */
  redraw(): void;
  /** once a second: the rates and the state */
  tick(): void;
}

// 0.2 m (blue) … 3.0 m (red), 256 colors
const DEPTH_LUT = new Uint8Array(256 * 3);
for (let i = 0; i < 256; ++i) {
  const t = i / 255;
  const clamp = (v: number) => Math.max(0, Math.min(1, v));
  DEPTH_LUT[i * 3] = Math.round(clamp(1.5 - Math.abs(4 * t - 3)) * 255);
  DEPTH_LUT[i * 3 + 1] = Math.round(clamp(1.5 - Math.abs(4 * t - 2)) * 255);
  DEPTH_LUT[i * 3 + 2] = Math.round(clamp(1.5 - Math.abs(4 * t - 1)) * 255);
}


const HOME = 0.6;  // m
const fpsText = (v: number) => (v > 0 ? `${v} fps` : '-');

export default (w: Window) => {
  const tagName = 'srf-realsense-camera-set';
  if (w.customElements.get(tagName)) return tagName;

  @elementDefine(tagName, { window: w })
  class RealSenseCameraSetImpl extends w.HTMLElement implements RealSenseCameraSet {
    label = '';
    topics!: RealSenseCameraSet['topics'];
    on = true;
    streams: Record<Stream, boolean> = { color: true, depth: true, points: true };
    changed!: RealSenseCameraSet['changed'];
    visible!: RealSenseCameraSet['visible'];
    particles = true;
    private frames = { color: 0, depth: 0, points: 0 };
    private at = { color: 0, depth: 0, aligned: 0 };
    private last: { color?: Image; depth?: Image; points?: Cloud } = {};
    private aligned = false;  // the legend of the depth
    private decoding = false;
    // point cloud: points in the depth optical frame (x right · y down · z forward), orbited by a virtual camera
    private orbit = { yaw: 0, pitch: 0, distance: HOME, center: [0, 0, HOME] };
    private cloud = { xyz: new Float32Array(), rgb: new Uint32Array(), count: 0, frame: '' };
    private dragging: { x: number; y: number; pan: boolean } | null = null;

    // One pane: header (box · name · size), image, legend (what it shows and how): all three look the same
    @onConnectedBody
    render() {
      const waiting = t('realsense-srf.realsense_camera.waiting');
      const pane = (stream: Stream, name: SrfViz.Said, canvas: string, tools = '') => {
        const info = `<div class="info">${waiting}</div>`;
        return `
          <div class="rs-camera-pane" data-pane="${stream}">
            <div class="rs-camera-head"><input type="checkbox" data-stream="${stream}"><div class="name">${name}</div>${tools ? `<div class="tools">${info}${tools}</div>` : info}</div>
            <div class="rs-camera-stage">${canvas}<div class="rs-camera-empty">${t('realsense-srf.realsense_camera.no_image')}</div></div>
            <div class="rs-camera-legend"></div>
          </div>
        `;
      };
      return `
        <style>
          srf-realsense-camera-set { display: flex; flex-direction: column; min-height: 320px; flex: 1; border-bottom: 1px solid #263041; }
          srf-realsense-camera-set.folded { min-height: 0; flex: none; }
          srf-realsense-camera-set.folded :is(.rs-camera-grid, .rate) { display: none; }
          .rs-camera-set-head { display: flex; align-items: center; gap: 12px; padding: 6px 12px 0; color: #e8eef8; font-size: 12px; font-weight: 600; }
          .rs-camera-set-head .stat { font-weight: 400; color: #8e9bb0; }
          .rs-camera-set-head label { display: inline-flex; align-items: center; gap: 4px; cursor: pointer; }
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
          .rs-camera-legend { padding: 4px 10px; border-top: 1px solid #263041; color: #7e8ca3; font-size: 11px; flex: none; }
          @media (max-width: 900px) { .rs-camera-grid { grid-template-columns: 1fr; } }
        </style>
        <div class="rs-camera-set-head"><label><input type="checkbox" data-on></label><span class="stat link">${waiting}</span><span class="stat rate"></span></div>
        <div class="rs-camera-grid">
          ${pane('color', t('realsense-srf.realsense_camera.color'), '<canvas class="rs-camera-canvas"></canvas>')}
          ${pane('depth', t('realsense-srf.realsense_camera.depth'), '<canvas class="rs-camera-canvas"></canvas>')}
          ${pane('points', t('realsense-srf.realsense_camera.point_cloud'), '<canvas class="rs-camera-canvas orbit" width="640" height="360"></canvas>', `<button data-reset>${t('realsense-srf.realsense_camera.reset_view')}</button>`)}
        </div>
      `;
    }

    @onConnectedAfter
    fill() {
      const { topics } = this, show = this.querySelector<HTMLInputElement>('[data-on]')!, label = show.parentElement as HTMLLabelElement;
      show.checked = this.on;
      label.append(` ${this.label}`);
      say(label, t('realsense-srf.realsense_camera.show_the_camera_of_this'), 'title');
      for (const stream of STREAMS) {
        const box = this.pane(stream).querySelector('input')!;
        box.checked = this.streams[stream];
        say(box, t('realsense-srf.realsense_camera.subscribe_off_not_received_from', topics[stream].join(' · ')), 'title');
      }
      say(this.querySelector<HTMLElement>('[data-reset]')!, t('realsense-srf.realsense_camera.back_to_the_cameras_own'), 'title');
      say(this.piece('color', 'legend'), t('realsense-srf.realsense_camera.color_2', topics.color[0]));
      say(this.piece('points', 'legend'), t('realsense-srf.realsense_camera.left_drag_orbit_right_or', topics.points[0]));
      this.showLegend();
      this.fold();
      this.redraw();
    }

    private pane(stream: Stream) { return this.querySelector<HTMLElement>(`[data-pane=${stream}]`)!; }
    private piece(stream: Stream, name: 'empty' | 'legend') { return this.pane(stream).querySelector<HTMLElement>(`.rs-camera-${name}`)!; }
    private info(stream: Stream) { return this.pane(stream).querySelector<HTMLElement>('.info')!; }
    private canvas(stream: Stream) { return this.pane(stream).querySelector('canvas')!; }
    private fold() { this.classList.toggle('folded', !this.on); }
    private showLegend() {
      const [raw, processed] = this.topics.depth;
      say(this.piece('depth', 'legend'), this.aligned ? t('realsense-srf.realsense_camera.depth_0_2_m_blue_2', processed) : t('realsense-srf.realsense_camera.depth_0_2_m_blue', raw));
    }

    @eventChangeDelegateLight('[data-on]')
    onShow(event: Event) {
      this.on = (event.target as HTMLInputElement).checked;
      this.changed('on');
      this.fold();
      this.redraw();
    }

    @eventChangeDelegateLight('[data-stream]')
    onReceive(event: Event) {
      const box = event.target as HTMLInputElement, stream = box.dataset.stream as Stream;
      this.streams[stream] = box.checked;
      this.changed(stream);
    }

    color(message: Image) {
      if (!this.on) return;
      this.frames.color += 1;
      this.at.color = performance.now();
      this.last.color = message;
      if (this.visible()) this.drawColor(message);
    }

    depth(message: Image, aligned: boolean) {
      if (!this.on) return;
      if (aligned) this.at.aligned = performance.now();
      else if (performance.now() - this.at.aligned < 1000) return;  // while processed depth arrives the raw one is neither drawn nor counted
      this.aligned = aligned;
      if (this.firstElementChild) this.showLegend();
      this.frames.depth += 1;
      this.at.depth = performance.now();
      this.last.depth = message;
      if (this.visible()) this.drawDepth(message);
    }

    points(message: Cloud) {
      if (!this.on) return;
      this.frames.points += 1;
      this.last.points = message;
      if (this.visible() && !this.dragging && this.parseCloud(message)) this.drawCloud();
    }

    redraw() {  // opening the tab draws the latest frames right away
      if (!this.on) return;
      const { color, depth, points } = this.last;
      if (color) this.drawColor(color);
      if (depth) this.drawDepth(depth);
      if (points && this.parseCloud(points)) this.drawCloud();
    }

    tick() {
      const { frames, at } = this;
      if (!this.firstElementChild) return;
      say(this.querySelector<HTMLElement>('.rate')!, t('realsense-srf.realsense_camera.color_depth_points', fpsText(frames.color), fpsText(frames.depth), fpsText(frames.points)));
      this.frames = { color: 0, depth: 0, points: 0 };
      const link = this.querySelector<HTMLElement>('.link')!;
      const set = (text: SrfViz.Said, level: string) => { say(link, text); link.className = `stat link ${level}`; };
      if (!this.on) set(t('realsense-srf.realsense_camera.hidden_not_received'), 'warn');
      else if (!at.color && !at.depth) set(t('realsense-srf.realsense_camera.no_camera_messages'), 'warn');
      else if (performance.now() - Math.max(at.color, at.depth) > 2500) set(t('realsense-srf.realsense_camera.stalled'), 'bad');
      else set(t('realsense-srf.realsense_camera.streaming'), 'ok');
    }

    // ---- drawing ----
    private context(stream: Stream, width: number, height: number) {
      const canvas = this.canvas(stream);
      if (canvas.width !== width || canvas.height !== height) canvas.width = width, canvas.height = height;
      return canvas.getContext('2d')!;
    }

    private size(stream: Stream, width: number, height: number, bytes: number) {
      this.piece(stream, 'empty').style.display = 'none';
      this.info(stream).textContent = `${width}×${height} · ${(bytes / 1024).toFixed(0)} KB`;
    }

    private drawColor(message: Image) {
      if (!this.firstElementChild) return;
      const { width, height, data, encoding } = message;
      if (!data) return void say(this.info('color'), t('realsense-srf.realsense_camera.waiting'));
      if (encoding === 'jpeg') {
        if (this.decoding) return;
        this.decoding = true;
        createImageBitmap(new Blob([data], { type: 'image/jpeg' })).then((bitmap) => {
          this.context('color', width, height).drawImage(bitmap, 0, 0, width, height);
          bitmap.close();
          this.size('color', width, height, data.length);
        }).catch(() => { say(this.info('color'), t('realsense-srf.realsense_camera.cannot_read_the_jpeg')); }).finally(() => { this.decoding = false; });
        return;
      }
      if (encoding !== 'rgb8' && encoding !== 'bgr8') return void say(this.info('color'), t('realsense-srf.realsense_camera.cannot_show', encoding));
      const context = this.context('color', width, height), image = context.createImageData(width, height);
      const step = message.step || width * 3, bgr = encoding === 'bgr8';
      for (let y = 0; y < height; ++y)
        for (let x = 0; x < width; ++x) {
          const s = y * step + x * 3, t = (y * width + x) * 4;
          image.data[t] = data[s + (bgr ? 2 : 0)];
          image.data[t + 1] = data[s + 1];
          image.data[t + 2] = data[s + (bgr ? 0 : 2)];
          image.data[t + 3] = 255;
        }
      context.putImageData(image, 0, 0);
      this.size('color', width, height, data.length);
    }

    private drawDepth(message: Image) {
      if (!this.firstElementChild) return;
      const { width, height, data, encoding } = message;
      if (data && encoding === '16UC1;zlib') {  // depth is zlib-compressed on the wire (srf topic_codec)
        new Response(new Blob([data]).stream().pipeThrough(new DecompressionStream('deflate'))).arrayBuffer()
          .then((raw) => this.drawDepth({ ...message, encoding: '16UC1', data: new Uint8Array(raw) }))
          .catch(() => { say(this.info('depth'), t('realsense-srf.realsense_camera.cannot_unpack_the_depth')); });
        return;
      }
      if (!data || encoding !== '16UC1') return void say(this.info('depth'), t('realsense-srf.realsense_camera.cannot_show', encoding));
      const context = this.context('depth', width, height), image = context.createImageData(width, height);
      for (let i = 0; i < width * height; ++i) {
        const out = i * 4;
        image.data[out + 3] = 255;
        if (this.particles && (((i % width) & 1) !== 0 || (((i / width) | 0) & 1) !== 0)) continue;  // 2x2 sample = particle
        const mm = data[i * 2] | (data[i * 2 + 1] << 8);
        if (mm === 0) continue;  // no return = black
        const c = Math.round(Math.max(0, Math.min(1, (mm / 1000 - 0.2) / 2.8)) * 255) * 3;
        image.data[out] = DEPTH_LUT[c], image.data[out + 1] = DEPTH_LUT[c + 1], image.data[out + 2] = DEPTH_LUT[c + 2];
      }
      context.putImageData(image, 0, 0);
      this.size('depth', width, height, data.length);
    }

    private parseCloud(message: Cloud) {
      const { cloud } = this;
      const field = (name: string) => message.fields.find((f) => f.name === name);
      const fx = field('x'), fy = field('y'), fz = field('z'), frgb = field('rgb');
      const count = message.width * message.height, step = message.point_step;
      if (!fx || !fy || !fz || !step || message.data.length < count * step) return false;
      const v = new DataView(message.data.buffer, message.data.byteOffset, message.data.byteLength);
      const little = !message.is_bigendian;
      if (cloud.xyz.length < count * 3) cloud.xyz = new Float32Array(count * 3), cloud.rgb = new Uint32Array(count);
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

    private drawCloud() {  // CPU projection with a z-buffer (a few ms for ~80k points)
      if (!this.firstElementChild) return;
      const { cloud, orbit } = this, canvas = this.canvas('points'), context = canvas.getContext('2d')!;
      const { width, height } = canvas;
      const image = context.createImageData(width, height);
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
      context.putImageData(image, 0, 0);
      this.piece('points', 'empty').style.display = cloud.count ? 'none' : '';
      say(this.info('points'), t('realsense-srf.realsense_camera.points_2', cloud.count.toLocaleString(), cloud.frame));
    }

    // ---- the hands on the point cloud ----
    @eventContextmenu('.orbit')
    onMenu(event: Event) { event.preventDefault(); }

    @eventPointerdown('.orbit')
    onDown(event: PointerEvent) {
      this.dragging = { x: event.clientX, y: event.clientY, pan: event.button === 2 || event.shiftKey };
      (event.currentTarget as HTMLElement).setPointerCapture(event.pointerId);
    }

    @eventPointermove('.orbit')
    onMove(event: PointerEvent) {
      const { dragging, orbit } = this, canvas = event.currentTarget as HTMLCanvasElement;
      if (!dragging) return;
      const dx = event.clientX - dragging.x, dy = event.clientY - dragging.y;
      if (dragging.pan) {
        const cy = Math.cos(orbit.yaw), sy = Math.sin(orbit.yaw), cp = Math.cos(orbit.pitch), sp = Math.sin(orbit.pitch);
        const right = [cy, 0, sy], down = [sy * sp, cp, -cy * sp];
        const scale = orbit.distance / (canvas.width * 0.71) * (canvas.width / canvas.clientWidth);
        for (let k = 0; k < 3; ++k) orbit.center[k] -= (right[k] * dx + down[k] * dy) * scale;
      } else {
        orbit.yaw += dx * 0.01;
        orbit.pitch = Math.max(-1.5, Math.min(1.5, orbit.pitch - dy * 0.01));
      }
      dragging.x = event.clientX, dragging.y = event.clientY;
      if (this.cloud.count) this.drawCloud();
    }

    @eventPointerup('.orbit')
    onUp() { this.dragging = null; }

    @eventWheel('.orbit', { passive: false })
    onWheel(event: WheelEvent) {
      event.preventDefault();
      this.orbit.distance = Math.max(0.05, Math.min(10, this.orbit.distance * Math.exp(event.deltaY * 0.001)));
      if (this.cloud.count) this.drawCloud();
    }

    @eventDblclick('.orbit')
    onHome() {
      this.orbit = { yaw: 0, pitch: 0, distance: HOME, center: [0, 0, HOME] };
      if (this.cloud.count) this.drawCloud();
    }

    @eventClickDelegateLight('[data-reset]')
    onReset() { this.onHome(); }
  }

  return tagName;
};

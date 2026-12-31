// <realsense-srf-panel>: what the camera node says about itself, its streams on and off, and the steps of the depth processor while one runs.
// RealSensePlugin.ts hands the values over. It only says which button was pressed
import { elementDefine, eventClickDelegateLight, onConnectedAfter, onConnectedBody } from '@dooboostore/simple-web-component';
import { say, t } from 'srf-viz/i18n';
import { setLevel } from 'srf-viz/util';

export type Status = SrfViz.Messages[10]['status'][number];
/** <process>/pose of the depth processor */
export interface Pose { steps?: Record<string, boolean>; fitted?: boolean; angle_deg?: number; dz_cm?: number; filled?: number; frame?: string; base_from_camera?: { t?: number[] } }

export const STREAMS: [key: string, parameter: string, label: SrfViz.Said][] = [  // [diagnostics key, RealSenseNode parameter, label]
  ['color_enabled', 'enable_color', t('realsense-srf.common.color')],
  ['depth_enabled', 'enable_depth', t('realsense-srf.common.depth')],
  ['pointcloud', 'pointcloud', t('realsense-srf.realsense.point_cloud')],
];
export const STEPS: [key: string, label: SrfViz.Said, title: SrfViz.Said][] = [
  ['mask', t('realsense-srf.realsense.mask'), t('realsense-srf.realsense.drop_the_pixels_the_camera')],
  ['range_filter', t('realsense-srf.realsense.range'), t('realsense-srf.realsense.drop_depth_beyond_max_range')],
  ['floor_fit', t('realsense-srf.realsense.floor_fit'), t('realsense-srf.realsense.fit_the_floor_plane_each')],
  ['body_filter', t('realsense-srf.realsense.body'), t('realsense-srf.realsense.drop_points_inside_the_robots')],
  ['fill_holes', t('realsense-srf.realsense.fill_gaps'), t('realsense-srf.realsense.join_depth_broken_up_inside')],
];

export interface RealSense extends HTMLElement {
  /** the names of the status, of the node and of the topic of the poses, for the texts. Set before the element is on the page */
  about: string;
  node: string;
  topic: string;
  /** the button of a stream (STREAMS) or of a step (STEPS) was pressed: it cannot be pressed again until this is done */
  toggleStream(stream: number): Promise<unknown>;
  toggleStep(step: number): Promise<unknown>;
  /** null: nothing came for a while */
  show(status: Status | null): void;
  /** null: no depth processor. live: it still sends */
  steps(pose: Pose | null, live: boolean): void;
}

const LEVELS = ['ok', 'warn', 'bad'];

export default (w: Window) => {
  const tagName = 'realsense-srf-panel';
  if (w.customElements.get(tagName)) return tagName;

  @elementDefine(tagName, { window: w })
  class RealSenseImpl extends w.HTMLElement implements RealSense {
    about = '';
    node = '';
    topic = '';
    toggleStream!: RealSense['toggleStream'];
    toggleStep!: RealSense['toggleStep'];
    private status: Status | null = null;
    private pose: Pose | null = null;
    private live = false;

    @onConnectedBody
    render() {
      const row = (name: string, label: SrfViz.Said) => `<div class="field"><label>${label}</label><div class="value" data-value="${name}">-</div></div>`;
      const buttons = (kind: string, labels: SrfViz.Said[]) => `<div class="btn-row">${labels.map((label, i) => `<button type="button" data-${kind}="${i}">${label}</button>`).join('')}</div>`;
      return `
        <style>
          realsense-srf-panel { display: contents; }
          realsense-srf-panel :is([data-value=color], [data-value=depth]) { font-weight: 600; }
        </style>
        ${row('status', t('realsense-srf.realsense.status'))}
        ${row('color', t('realsense-srf.common.color'))}
        ${row('depth', t('realsense-srf.common.depth'))}
        ${row('frames', t('realsense-srf.common.frames'))}
        ${row('device', t('realsense-srf.common.device'))}
        ${row('topics', t('realsense-srf.common.topics'))}
        ${row('streams', t('realsense-srf.common.streams'))}
        ${buttons('stream', STREAMS.map(([, , label]) => label))}
        <div class="steps" hidden>
          ${STEPS.map(([key, label]) => row(key, label)).join('')}
          ${row('fit', t('realsense-srf.realsense.floor_this_frame'))}
          ${row('fill', t('realsense-srf.realsense.filled_this_frame'))}
          ${row('pose', t('realsense-srf.realsense.camera_fitted'))}
          ${buttons('step', STEPS.map(([, label]) => label))}
        </div>
      `;
    }

    @onConnectedAfter
    fill() {
      STREAMS.forEach(([, parameter], i) => say(this.button('stream', i), t('realsense-srf.realsense.realsensenode_parameter_2', this.node, parameter), 'title'));
      STEPS.forEach(([, , title], i) => say(this.button('step', i), title, 'title'));
      this.draw();
      this.drawSteps();
    }

    show(status: Status | null) {
      this.status = status;
      if (this.firstElementChild) this.draw();
    }

    steps(pose: Pose | null, live: boolean) {
      this.pose = pose;
      this.live = live;
      if (this.firstElementChild) this.drawSteps();
    }

    private button(kind: 'stream' | 'step', i: number) { return this.querySelector<HTMLButtonElement>(`[data-${kind}="${i}"]`)!; }
    private write(name: string, text: SrfViz.Said, level = '') { setLevel(this.querySelector<HTMLElement>(`[data-value=${name}]`)!, text, level); }

    private draw() {
      const { status } = this;
      if (!status) {
        this.write('status', t('realsense-srf.realsense.no_data_2', this.about));
        for (const name of ['color', 'depth', 'frames', 'device', 'topics', 'streams']) this.write(name, '-');
        return;
      }
      const values = new Map((status.values || []).map((entry) => [entry.key, entry.value]));
      const get = (key: string) => values.get(key) ?? '-';
      this.write('status', status.message || '-', LEVELS[Math.min(status.level, 2)]);
      this.write('color', t('realsense-srf.common.fps_age_s', get('color_fps'), get('color_age')), Number(get('color_age')) > 2 ? 'warn' : '');
      this.write('depth', t('realsense-srf.common.fps_age_s', get('depth_fps'), get('depth_age')), Number(get('depth_age')) > 2 ? 'warn' : '');
      this.write('frames', t('realsense-srf.common.color_depth', get('color_frames'), get('depth_frames')));
      this.write('device', `serial ${get('serial')} · fw ${get('firmware')}`);
      this.write('topics', `${get('color_topic')} · ${get('depth_topic')}`);
      this.write('streams', t((tr) => STREAMS.map(([key, , label]) => `${tr(label)} ${tr(get(key))}`).join(' · ')));
      STREAMS.forEach(([key, , label], i) => say(this.button('stream', i), get(key) === 'on' ? t('realsense-srf.realsense.off_3', label) : t('realsense-srf.realsense.on_3', label)));
    }

    private drawSteps() {
      const { pose, live } = this, on = pose?.steps || {};
      this.querySelector<HTMLElement>('.steps')!.hidden = !pose;
      STEPS.forEach(([key, label], i) => {
        if (!live) this.write(key, '-');
        else this.write(key, on[key] ? t('realsense-srf.realsense.on') : t('realsense-srf.realsense.off'), on[key] ? 'ok' : 'warn');
        say(this.button('step', i), on[key] ? t('realsense-srf.realsense.off_3', label) : t('realsense-srf.realsense.on_3', label));
      });
      const at = pose?.base_from_camera?.t || [];
      this.write('pose', pose && at.length === 3 ? `${pose.frame} · (${at.map((v) => Number(v).toFixed(3)).join(', ')}) m` : '-');
      if (!pose || !live) {
        this.write('mask', t('realsense-srf.realsense.no_2', this.topic));
        this.write('fit', '-');
        this.write('fill', '-');
        return;
      }
      if (!on.floor_fit) this.write('fit', '-');
      else if (pose.fitted) this.write('fit', t('realsense-srf.realsense.cm_corrected', Number(pose.angle_deg).toFixed(2), (Number(pose.dz_cm) >= 0 ? '+' : '') + Number(pose.dz_cm).toFixed(1)), 'ok');
      else this.write('fit', t('realsense-srf.common.not_fitted_too_few_floor'), 'warn');
      this.write('fill', on.fill_holes ? `${Number(pose.filled || 0)} px` : '-');
    }

    private async press(event: Event, toggle: (i: number) => Promise<unknown>) {
      const button = (event.target as HTMLElement).closest('button')!;
      button.disabled = true;
      await toggle(Number(button.dataset.stream ?? button.dataset.step));
      button.disabled = false;
    }

    @eventClickDelegateLight('[data-stream]')
    onStream(event: Event) { return this.press(event, this.toggleStream); }

    @eventClickDelegateLight('[data-step]')
    onStep(event: Event) { return this.press(event, this.toggleStep); }
  }

  return tagName;
};

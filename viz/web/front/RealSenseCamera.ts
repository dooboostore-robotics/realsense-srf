// <srf-realsense-camera>: the tab: whose camera it is at the top, below it one <srf-realsense-camera-set> per App. camera.ts says which
import { elementDefine, eventChangeDelegateLight, onConnectedAfter, onConnectedBody } from '@dooboostore/simple-web-component';
import { say, t } from 'srf-viz/i18n';
import type { RealSenseCameraSet } from './RealSenseCameraSet.ts';

export interface RealSenseBaseHardware extends HTMLElement {
  /** set before the element is on the page */
  heading: string;
  /** draw every other depth pixel: the box was clicked */
  particles(on: boolean): void;
  /** the sets from top to bottom, and what stands there without any */
  show(sets: RealSenseCameraSet[], nothing: SrfViz.Said): void;
  /** the line at the top: which Apps, and which of them send no camera ('' = all do) */
  tell(apps: SrfViz.Said, missing: SrfViz.Said): void;
}

export default (w: Window) => {
  const tagName = 'srf-realsense-camera';
  if (w.customElements.get(tagName)) return tagName;

  @elementDefine(tagName, { window: w })
  class RealSenseCameraImpl extends w.HTMLElement implements RealSenseBaseHardware {
    heading = '';
    particles!: RealSenseBaseHardware['particles'];
    private every = true;  // the box
    private sets: RealSenseCameraSet[] = [];
    private nothing: SrfViz.Said = '';
    private apps: SrfViz.Said = '';
    private missing: SrfViz.Said = '';

    @onConnectedBody
    render() {
      return `
        <style>
          srf-realsense-camera { position: absolute; inset: 0; box-sizing: border-box; display: flex; flex-direction: column; background: #0b0f15; min-height: 0; }
          .rs-camera-toolbar { display: flex; align-items: center; gap: 16px; padding: 8px 12px; border-bottom: 1px solid #263041; background: #121821; color: #cdd6e4; font-size: 12px; flex: none; }
          .rs-camera-toolbar .title { font-weight: 600; color: #e8eef8; }
          .rs-camera-toolbar .stat { color: #8e9bb0; white-space: nowrap; }
          .rs-camera-apps { display: flex; align-items: center; gap: 10px; flex-wrap: wrap; }
          .rs-camera-apps .none { color: #667286; }
          .rs-camera-sets { flex: 1; min-height: 0; overflow: auto; display: flex; flex-direction: column; gap: 6px; padding-bottom: 8px; }
          .rs-camera-empty { position: absolute; inset: 0; display: flex; align-items: center; justify-content: center; color: #667286; font-size: 13px; text-align: center; padding: 12px; }
          .rs-camera-empty[hidden] { display: none; }
        </style>
        <div class="rs-camera-toolbar">
          <div class="title"></div>
          <div class="rs-camera-apps"><span></span><span class="none"></span></div>
          <label class="stat"><input type="checkbox"><span>${t((tr) => ` ${tr('realsense-srf.realsense_camera.particles')}`)}</span></label>
        </div>
        <div class="rs-camera-sets"><div class="rs-camera-empty"></div></div>
      `;
    }

    @onConnectedAfter
    fill() {
      this.querySelector('.title')!.textContent = this.heading;
      this.querySelector('input')!.checked = this.every;
      say(this.querySelector<HTMLElement>('label')!, t('realsense-srf.realsense_camera.draws_every_other_depth_pixel'), 'title');
      this.place();
      this.write();
    }

    show(sets: RealSenseCameraSet[], nothing: SrfViz.Said) {
      this.sets = sets;
      this.nothing = nothing;
      if (this.firstElementChild) this.place();
    }

    tell(apps: SrfViz.Said, missing: SrfViz.Said) {
      this.apps = apps;
      this.missing = missing;
      if (this.firstElementChild) this.write();
    }

    /** A set that stands right stays untouched: one that is put in anew is made anew */
    private place() {
      const box = this.querySelector('.rs-camera-sets')!, empty = this.querySelector<HTMLElement>('.rs-camera-sets > .rs-camera-empty')!;
      for (const node of [...box.children]) if (node !== empty && !this.sets.includes(node as RealSenseCameraSet)) node.remove();
      this.sets.forEach((set, i) => { if (box.children[i] !== set) box.insertBefore(set, box.children[i]); });
      empty.hidden = !!this.sets.length;
      say(empty, this.nothing);
    }

    private write() {
      const [apps, none] = this.querySelectorAll<HTMLElement>('.rs-camera-apps > span');
      say(apps, this.apps);
      say(none, this.missing);
      none.hidden = !this.missing;
    }

    @eventChangeDelegateLight('.rs-camera-toolbar input')
    onParticles(event: Event) {
      this.every = (event.target as HTMLInputElement).checked;
      this.particles(this.every);
    }
  }

  return tagName;
};

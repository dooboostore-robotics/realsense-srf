import { DeviceStatus } from 'srf-viz/device_status';
import { t } from 'srf-viz/i18n';
import { Cameras } from './Cameras.ts';
import { DepthProcessor } from './DepthProcessor.ts';
import { LivePoints } from './LivePoints.ts';
import defineRealSense, { STEPS, STREAMS, type RealSense } from './RealSense.ts';
import type { RealSenseHost, RealSenseNames } from './RealSenseHost.ts';

/**
 * RealSense (realsense_srf): the "RealSense Camera" tab (Cameras), the live points on the 3D view (LivePoints) and the panel:
 *   camera     — the diagnostics status from RealSenseSensor: level, message, color/depth fps and frame age.
 *   streams    — color · depth · point cloud on/off (RealSenseNode enable_color · enable_depth · pointcloud through params/set;
 *                the state comes back in the same diagnostics status).
 *   processing — when a DepthProcessorNode runs: one toggle per step through its parameters (params/set) and this
 *                frame's floor correction / filled pixels from <process>/pose. Hidden until that topic arrives.
 */
export class RealSensePlugin implements SrfViz.PluginDefinition {
  private readonly panel: RealSense;
  private readonly status: DeviceStatus;
  private readonly processor: DepthProcessor;
  private timer = 0;
  readonly main: SrfViz.PluginMain;
  readonly menu: SrfViz.PluginMenu;
  readonly overlays: SrfViz.Overlay[];

  constructor(private readonly host: RealSenseHost, private readonly names: RealSenseNames) {
    const { window } = host, topic = `${names.process}/pose` as const, cameras = new Cameras(host, names);
    this.overlays = [new LivePoints(host, names.points)];
    this.main = { id: 'camera', title: t('realsense-srf.common.realsense_camera'), apps: 'none', factory: cameras.element, connected: () => cameras.view(true), disconnected: () => cameras.view(false) };  // 보일 App = 헤더 대상
    this.panel = Object.assign(window.document.createElement(defineRealSense(window)) as RealSense, { about: names.status, node: names.camera, topic, toggleStream: (stream: number) => this.toggleStream(stream), toggleStep: (step: number) => this.toggleStep(step) });
    this.menu = {
      title: 'RealSense', factory: this.panel,
      connected: () => { this.timer = window.setInterval(() => this.show(), 1000); this.show(); },
      disconnected: () => window.clearInterval(this.timer),
    };
    this.processor = new DepthProcessor(host, topic, () => this.show());
    this.status = new DeviceStatus(host, names.status, () => this.show());
    host.references.subscribe(() => this.show());  // 로봇 여럿: 보는 로봇의 것을 보인다
  }

  private show() {
    if (!this.status) return;  // what was there already, told while this is being made
    this.panel.show(this.status.now);
    this.panel.steps(this.processor.pose, this.processor.live);
  }

  /** the state shows once the next diagnostics arrive (~1 s) */
  private toggleStream(stream: number) {
    const [key, parameter, label] = STREAMS[stream];
    return this.set(this.names.camera, parameter, this.status.value(key) !== 'on', label);
  }

  private toggleStep(step: number) {
    const [key, label] = STEPS[step];
    return this.set(this.names.processor, key, !this.processor.pose?.steps?.[key], label);
  }

  private async set(node: string, parameter: string, next: boolean, label: SrfViz.Said) {
    const { results } = await this.host.callService('params/set', { node, parameters: { [parameter]: next } })
      .catch((error: Error) => ({ results: [{ successful: false, reason: error.message }] }));
    const result: Partial<SrfViz.ParameterResult> = results?.[0] ?? {};
    this.host.toast(t((tr) => `${tr(label)}: ${result.successful ? next ? tr('realsense-srf.realsense.on') : tr('realsense-srf.realsense.off') : result.reason || tr('realsense-srf.realsense.failed')}`));
  }
}

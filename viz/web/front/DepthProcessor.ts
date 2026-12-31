import type { Pose } from './RealSense.ts';
import type { RealSenseHost } from './RealSenseHost.ts';

const NO_DATA = 2500;  // ms

/** What a DepthProcessorNode says about its last frame (<process>/pose): its steps, the floor it found */
export class DepthProcessor {
  /** null: there is none */
  pose: Pose | null = null;
  private at = 0;

  constructor(host: RealSenseHost, topic: `${string}/pose`, heard: () => void) {
    host.registerTopic({ name: topic, kind: 2, qos: 'default', source: 'RealSense' }).catch(() => {});
    host.subscribe(topic, ({ data }) => {
      try { this.pose = JSON.parse(data); } catch { return; }
      this.at = performance.now();
      heard();
    });
    host.references.subscribe(() => { this.pose = null; });
  }

  /** it still sends */
  get live() { return performance.now() - this.at <= NO_DATA; }
}

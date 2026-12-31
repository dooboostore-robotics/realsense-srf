// Module URL options: ?status=<diagnostics name> · ?camera=<RealSenseNode> · ?node=<depth processor node> · ?process=<processed depth topic>
//   · ?color=<color topic> · ?depth=<raw depth topic> · ?points=<point cloud topic>
import type { RealSenseHost, RealSenseNames } from './RealSenseHost.ts';
import { RealSensePlugin } from './RealSensePlugin.ts';

const params = new URL(import.meta.url).searchParams;
const names: RealSenseNames = {
  status: params.get('status') || 'RealSense D435',
  camera: params.get('camera') || 'realsense',
  processor: params.get('node') || 'depth_processor',
  color: params.get('color') || 'camera/color/image_raw',
  depth: params.get('depth') || 'camera/depth/image_rect_raw',
  process: params.get('process') || 'camera/depth/image_rect_raw/process',
  points: params.get('points') || 'camera/depth/color/points',
};

export default { realsense: (host: RealSenseHost) => new RealSensePlugin(host, names) };

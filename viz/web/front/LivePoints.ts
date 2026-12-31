import { t } from 'srf-viz/i18n';
import { drawCloudAt } from 'srf-viz/points3d';
import type { RealSenseHost } from './RealSenseHost.ts';

/** 3D 탭: 카메라가 지금 보는 점 구름 (SLAM 모드와 상관없이 — RViz 의 PointCloud2 표시처럼). 받은 장마다 한 번 풀고, 카메라 프레임을 map 으로 옮겨 그린다 */
export class LivePoints implements SrfViz.Overlay {
  readonly key = 'camera_points';
  readonly topics = ['camera/depth/color/points'];
  readonly label = t('realsense-srf.realsense.camera_points_live');
  readonly tool = t('realsense-srf.realsense.points');
  readonly color = '#4fc3f7';
  readonly order = 21;

  constructor(private readonly host: RealSenseHost, private readonly topic: string) {}

  draw2d() {}

  draw3d(_: CanvasRenderingContext2D, info: SrfViz.View3d) {
    const cloud = this.host.latest(this.topic), pose = cloud?.fields && this.host.frameTransform3d(cloud.header.frame);
    if (cloud && pose) drawCloudAt(info, this.key, cloud, pose);
  }
}

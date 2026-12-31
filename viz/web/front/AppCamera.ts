import type { RealSenseHost } from './RealSenseHost.ts';
import defineRealSenseCameraSet, { STREAMS, type RealSenseCameraSet, type Stream } from './RealSenseCameraSet.ts';

/** what every App has in common in the tab */
export interface CameraTab {
  topics: Record<Stream, string[]>;
  particles: boolean;
  visible(): boolean;
  /** what is received of an App is new */
  received(): void;
}

/**
 * App 하나의 카메라: Color · Depth · Point Cloud 한 벌과, 이 App 의 토픽을 게이트웨이에서 받고 끊는 일. 탭이 안 보이거나 벌 머리의 체크를 끄면 다 끊는다 — 영상은 Wi-Fi 로 무겁다.
 * 끈 것은 App 이름으로 주소에: cameraoff=App 이름들 · cameraoff.<App 이름>=끈 창들 (color · depth · points)
 */
export class AppCamera {
  readonly set: RealSenseCameraSet;
  readonly receiving: Partial<Record<Stream, boolean>> = {};
  private readonly app: string;

  constructor(private readonly host: RealSenseHost, origin: string, private readonly tab: CameraTab) {
    const { window, router } = host;
    this.app = host.apps().find((app) => app.origin === origin)?.name || origin;
    const key = 'cameraoff.' + this.app, off = (name: string) => router.getSearchParams().getAll(name);
    const set = this.set = window.document.createElement(defineRealSenseCameraSet(window)) as RealSenseCameraSet;
    set.label = host.appLabel(origin);
    set.topics = tab.topics;
    set.on = !off('cameraoff').includes(this.app);
    for (const stream of STREAMS) set.streams[stream] = !off(key).includes(stream);
    set.particles = tab.particles;
    set.visible = () => tab.visible();
    set.changed = (which) => {
      const [name, what, on] = which === 'on' ? ['cameraoff', this.app, set.on] as const : [key, which, set.streams[which]] as const, others = off(name).filter((one) => one !== what);
      router.replaceUpsertSearchParam({ [name]: on ? others : [...others, what] });
      this.receive();
    };
    window.setTimeout(() => this.receive(), 0);
  }

  /** what is wanted, or whether the tab is seen, has changed */
  receive() {
    const { set, tab, app } = this;
    for (const stream of STREAMS) {
      const on = tab.visible() && set.on && set.streams[stream];
      if (this.receiving[stream] === on) continue;
      this.receiving[stream] = on;
      for (const name of tab.topics[stream]) this.host.callService(on ? 'topic/subscribe' : 'topic/unsubscribe', { name, app }).catch(() => {});
    }
    tab.received();
  }
}

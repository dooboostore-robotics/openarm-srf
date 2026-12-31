import { DeviceStatus } from 'srf-viz/device_status';
import { t } from 'srf-viz/i18n';
import { ArmMover, type Moving } from './ArmMover.ts';
import defineArms, { type Arms } from './Arms.ts';
import { ArmView, type ArmViewHost } from './ArmView.ts';

export type OpenArmHost = {
  subscribe(name: 'joint_states', callback: (message: SrfViz.Messages[7]) => void): () => void;
  subscribe(name: 'diagnostics', callback: (message: SrfViz.Messages[10]) => void): () => void;
  latest(name: 'robot_description'): { data: string } | undefined;
  callService(name: `openarm/${string}`, request: Record<string, unknown>, options: { timeoutMs: number }): Promise<Moving>;
} & ArmViewHost;
/** mover: that of the panel, for a tab of an app that shows the ways of the arms too (examples/openarm) */
export interface OpenArmApi { mover: ArmMover }

const DRAW_MS = 100;

/** 두 팔의 관절마다 각도 · 부하 · 오류 · 토크, 그리고 움직이기. 관절의 이름은 joint_states 에서, 종류와 한계는 robot_description 에서 */
export class OpenArmPlugin implements SrfViz.PluginDefinition {
  readonly main: SrfViz.PluginMain;
  readonly menu: SrfViz.PluginMenu<Arms>;
  readonly api: OpenArmApi;
  private timer = 0;

  constructor(host: OpenArmHost) {
    const { window } = host, mover = new ArmMover(window, (what, params) => host.callService(`openarm/${what}`, params, { timeoutMs: 2000 }));
    const arms = window.document.createElement(defineArms(window)) as Arms;
    arms.mover = mover;
    mover.onTell = (text) => arms.tell(text);
    mover.onDriving = (on) => arms.drive(on);
    host.subscribe('joint_states', (state) => arms.show(state, host.latest('robot_description')?.data ?? ''));
    const status = new DeviceStatus(host, 'OpenArm', (said) => arms.status(said));  // diagnostics_name of the node openarm
    const draw = () => {
      if (!status.now) arms.status(null);
      arms.draw();
    };
    this.api = { mover };
    this.main = new ArmView(host, mover).main;
    host.references.subscribe(() => arms.clear());  // 다른 App 의 값을 남겨 두지 않는다. ArmView 가 먼저 듣는다
    this.menu = {
      title: t('openarm-srf.arms.panel'),
      factory: arms,
      connected: () => {
        this.timer = window.setInterval(draw, DRAW_MS);
        draw();
      },
      disconnected: () => window.clearInterval(this.timer),
    };
  }
}

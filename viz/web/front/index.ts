import { t } from 'srf-viz/i18n';
import { ArmMover, type Moving } from './ArmMover.ts';
import { ArmView, type ArmViewHost } from './ArmView.ts';
import defineArms, { type Arms } from './Arms.ts';

// For a tab of an app that moves the arms too (import … from 'openarm-srf'): examples/openarm
export { ArmWays, GHOST, NO_WAY } from './ArmWays.ts';
export type { ArmMover } from './ArmMover.ts';
/** that of the panel, null before it is there */
export let mover: ArmMover | null = null;

type ArmsHost = {
  onTopic(name: 'joint_states', callback: (message: SrfViz.Messages[7]) => void): () => void;
  onTopic(name: 'diagnostics', callback: (message: SrfViz.Messages[10]) => void): () => void;
  latest(name: 'robot_description'): { data: string } | undefined;
  rpc(method: `openarm/${string}`, params: Record<string, unknown>, timeoutMs: number): Promise<Moving>;
} & ArmViewHost;

export const plugins = {
  /** 두 팔의 관절마다 각도 · 부하 · 오류 · 토크, 그리고 움직이기. 관절의 이름은 joint_states 에서, 종류와 한계는 robot_description 에서 */
  openarm(host: ArmsHost) {
    const own = mover = new ArmMover((what, params) => host.rpc(`openarm/${what}`, params, 2000));
    const arms = document.createElement(defineArms(window)) as Arms;
    arms.mover = own;
    host.addPanel(t('openarm-srf.arms.panel')).append(arms);
    host.onTopic('joint_states', (state) => arms.show(state, host.latest('robot_description')?.data ?? ''));
    host.onTopic('diagnostics', ({ status }) => {
      const said = status.find(({ name }) => name === 'OpenArm');  // diagnostics_name of the node openarm
      if (said) arms.status(said);
    });
    new ArmView(host, own);
    window.addEventListener('app-reference', () => arms.clear());  // 다른 App 의 값을 남겨 두지 않는다
  },
};

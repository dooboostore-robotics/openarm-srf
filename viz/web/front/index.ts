import { OpenArmPlugin, type OpenArmHost } from './OpenArmPlugin.ts';

// For a tab of an app that moves the arms too (import … from 'openarm-srf'): examples/openarm
export { ArmWays, GHOST, NO_WAY } from './ArmWays.ts';
export type { OpenArmApi } from './OpenArmPlugin.ts';

export default { openarm: (host: OpenArmHost) => new OpenArmPlugin(host) };

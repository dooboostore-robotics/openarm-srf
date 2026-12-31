// <openarm-srf-arms>: both arms, joint by joint (Joint.ts), whether they still send, what is wrong, and the torque of all of them.
// With "Move the arms" on, a slider under each joint moves it (ArmMover.ts)
import { elementDefine, eventClickDelegateLight, onConnectedAfter, onConnectedBody, onDisconnected } from '@dooboostore/simple-web-component';
import { say, t } from 'srf-viz/i18n';
import { elementOf, setLevel } from 'srf-viz/util';
import type { ArmMover } from './ArmMover.ts';
import defineJoint, { type Joint } from './Joint.ts';
import { limitsOf, type Limits } from './limits.ts';

interface Row { name: string; index: number; limits?: Limits; view: Joint }

export interface Arms extends HTMLElement {
  /** set before the element is on the page */
  mover: ArmMover;
  /** joint_states as it came, and the URDF */
  show(state: { names: readonly string[]; positions: readonly number[]; efforts: readonly number[] }, urdf: string): void;
  /** what the arms say of themselves on `diagnostics`, null = nothing for a while */
  status(status: SrfViz.Messages[10]['status'][number] | null): void;
  clear(): void;
  /** what went wrong with moving, '' = nothing any more */
  tell(text: SrfViz.Said): void;
  /** this page moves the arms, or not any more */
  drive(on: boolean): void;
  /** again and again while the panel is shown */
  draw(): void;
}

const SILENT_MS = 1000;  // without joint_states for so long the arms are away
const CONFIRM_MS = 3000;

export default (w: Window) => {
  const tagName = 'openarm-srf-arms';
  if (w.customElements.get(tagName)) return tagName;

  @elementDefine(tagName, { window: w })
  class ArmsImpl extends w.HTMLElement implements Arms {
    private rows: Row[] = [];
    private drawn = '';  // the names and the URDF that the rows were made of
    private names: readonly string[] = [];
    private positions: readonly number[] = [];
    private efforts: readonly number[] = [];
    private said = new Map<string, string>();  // the values of the last status
    private sure = 0;  // until then the next press of the torque switch lets the arms go
    private urdf = '';
    private at = 0;  // when the last joint_states came, 0 = never
    private trouble: { text: string; level: string } | null = null;
    private note: SrfViz.Said = '';
    mover!: ArmMover;

    @onConnectedBody
    render() {
      return `
        <style>
          openarm-srf-arms { display: block; }
          openarm-srf-arms h4 { margin: 12px 0 4px; }
          openarm-srf-arms .btn-row + .btn-row { margin-top: 6px; }
          openarm-srf-arms .all[aria-checked=true] { background: #1f6f4a; border-color: #54d18c; }
          openarm-srf-arms .all.sure { background: #7a4a12; border-color: #ffb36b; }
          openarm-srf-arms .trouble { overflow-wrap: anywhere; }
          openarm-srf-arms .trouble:empty { display: none; }
          openarm-srf-arms.driving .move { background: #1f6f4a; border-color: #54d18c; }
          openarm-srf-arms .note:empty { display: none; }
          openarm-srf-arms .note { color: #ff6b6b; margin: 6px 0; overflow-wrap: anywhere; }
          openarm-srf-arms .old { opacity: .45; }
        </style>
        <div class="state"></div>
        <div class="trouble" role="status"></div>
        <div class="btn-row">
          <button type="button" class="move" aria-pressed="false">${t('openarm-srf.arms.move')}</button>
          <button type="button" class="halt danger">${t('openarm-srf.arms.stop')}</button>
        </div>
        <div class="btn-row">
          <button type="button" class="home">${t('openarm-srf.arms.home')}</button>
          <button type="button" class="all" role="switch"></button>
        </div>
        <div class="note" role="status"></div>
        <div class="arms"></div>
      `;
    }

    @onConnectedAfter
    fill() {
      this.drive(this.mover.driving);
      this.tell(this.note);
      if (this.trouble) this.drawTrouble();
      this.draw();
    }

    @onDisconnected
    stop() {
      if (this.mover.driving) void this.mover.halt();
    }

    @eventClickDelegateLight('.move')
    onMove() { return this.mover.driving ? this.mover.halt() : this.mover.start(); }

    @eventClickDelegateLight('.halt')
    onHalt() { return this.mover.halt(); }

    @eventClickDelegateLight('.home')
    onHome() { return this.mover.home(); }

    /** letting go asks once more: the arms fall */
    @eventClickDelegateLight('.all')
    async onTorque() {
      const on = this.said.get('state') === 'active';
      if (on && performance.now() > this.sure) {
        this.sure = performance.now() + CONFIRM_MS;
        return this.drawTorque();
      }
      this.sure = 0;
      await this.mover.torque({ on: !on });
    }

    private drawTorque() {
      const button = this.querySelector<HTMLButtonElement>('.all')!, state = this.said.get('state'), on = state === 'active', sure = performance.now() < this.sure;
      button.disabled = !state;
      button.classList.toggle('sure', sure);
      button.setAttribute('aria-checked', String(on));
      say(button, t(sure ? 'openarm-srf.arms.torque_all_sure' : !state ? 'openarm-srf.arms.torque_all_unknown' : on ? 'openarm-srf.arms.torque_all_on' : 'openarm-srf.arms.torque_all_off'));
    }

    show({ names, positions, efforts }: Parameters<Arms['show']>[0], urdf: string) {
      [this.names, this.positions, this.efforts, this.urdf, this.at] = [names, positions, efforts, urdf, Date.now()];
    }

    status(status: Parameters<Arms['status']>[0]) {
      this.said = new Map(status?.values.map(({ key, value }) => [key, value]));
      this.trouble = status && { text: status.level ? status.message : '', level: status.level > 1 ? 'bad' : 'warn' };
      this.drawTrouble();
    }

    private drawTrouble() {
      const box = this.querySelector<HTMLElement>('.trouble');  // not there before the panel was shown
      if (!box) return;
      if (this.trouble) setLevel(box, this.trouble.text, this.trouble.level);
      else box.textContent = '';
    }

    tell(text: SrfViz.Said) {
      this.note = text;
      const box = this.querySelector<HTMLElement>('.note');
      if (box) say(box, text);
    }

    drive(on: boolean) {
      this.classList.toggle('driving', on);
      this.querySelector('.move')?.setAttribute('aria-pressed', String(on));
    }

    clear() {
      this.mover.clear();
      [this.names, this.positions, this.efforts, this.urdf, this.at] = [[], [], [], '', 0];
      this.status(null);
    }

    draw() {
      if (!this.firstElementChild) return;  // the body comes a moment after the element
      const state = this.querySelector<HTMLElement>('.state')!, arms = this.querySelector<HTMLElement>('.arms')!;
      const silent = Date.now() - this.at, old = silent > SILENT_MS;
      say(state, !this.at ? t('openarm-srf.arms.waiting') : old ? t('openarm-srf.arms.silent', Math.floor(silent / 1000)) : t('openarm-srf.arms.connected'));
      state.style.color = old ? '#ff6b6b' : '#54d18c';
      arms.classList.toggle('old', old);
      const made = JSON.stringify([this.names, this.urdf]);
      if (made !== this.drawn) {
        this.drawn = made;
        this.make(arms);
        return;  // a new row has nothing to show in until it is on the page
      }
      this.drawTorque();
      for (const { name, index, view } of this.rows) {
        const torque = this.said.get(`${name}/torque`);
        view.show(this.positions[index], this.efforts[index], this.mover.goal(name));
        view.state(torque === undefined ? null : torque === 'on', this.said.get(`${name}/error`) ?? '');
      }
    }

    private make(arms: HTMLElement) {
      const element = elementOf(w.document), joints = limitsOf(this.urdf), sides = new Map<string, HTMLElement>();
      this.rows = [];
      arms.replaceChildren();
      const sorted = this.names.map((name, index) => ({ name, index, limits: joints.get(name) }))
        .sort((a, b) => Number(!!a.limits?.linear) - Number(!!b.limits?.linear) || a.name.localeCompare(b.name));  // the gripper stands last
      for (const { name, index, limits } of sorted) {
        const [, side, rest] = /(left|right)_(.+)$/.exec(name) ?? ['', 'other', name];
        if (joints.size && !limits) continue;
        if (!sides.has(side)) {
          const one = element('section');
          one.append(element('h4', '', t(`openarm-srf.arms.${side}`)));
          sides.set(side, one);
        }
        const view = w.document.createElement(defineJoint(w)) as Joint;
        view.joint = name;
        view.label = limits?.linear ? t('openarm-srf.arms.gripper') : rest;
        view.limits = limits;
        view.onMove = (to) => this.mover.slide(name, to);
        view.onTorque = (on) => void this.mover.torque({ on, joint: name });
        sides.get(side)!.append(view);
        this.rows.push({ name, index, limits, view });
      }
      arms.append(...sides.values());
    }
  }

  return tagName;
};

// <openarm-srf-screen>: the canvas of the OpenArm tab, and under it the bar with what was planned
import { elementDefine, onConnectedAfter, onConnectedBody } from '@dooboostore/simple-web-component';

export interface ArmScreen extends HTMLElement {
  /** set before the element is on the page */
  parts: HTMLElement[];
}

export default (w: Window) => {
  const tagName = 'openarm-srf-screen';
  if (w.customElements.get(tagName)) return tagName;

  @elementDefine(tagName, { window: w })
  class ArmScreenImpl extends w.HTMLElement implements ArmScreen {
    parts: HTMLElement[] = [];

    @onConnectedBody
    render() { return '<style>openarm-srf-screen { display: contents; }</style>'; }

    @onConnectedAfter
    fill() { this.append(...this.parts); }
  }

  return tagName;
};

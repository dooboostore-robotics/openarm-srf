// 웹 OpenArm 칸과 탭 (artifacts/viz/web/openarm_srf.js) 을 진짜 Chrome 에서, host 만 흉내 내어: 멈춘 뒤 · 다른 App 을 고른 뒤 · 탭을 떠난 뒤에 팔로 나가는 것.
//   node test_web.mjs <srf-viz 폴더> [openarm_srf.js]
import assert from 'node:assert/strict';
import { readFile } from 'node:fs/promises';
import { createServer } from 'node:http';
import { resolve } from 'node:path';
import { fileURLToPath } from 'node:url';

const viz = resolve(process.argv[2]), js = process.argv[3] ?? fileURLToPath(new URL('../../artifacts/viz/web/openarm_srf.js', import.meta.url));
const { hasChrome, open } = await import(viz + '/tests/web/browser.mjs');
if (!hasChrome()) { console.log('no Chrome: skipped'); process.exit(0); }

// 브라우저 안에서 돈다. sent = 팔로 나간 것 [무엇, ★]
const PAGE = async () => {
  const sent = [], topics = {}, body = document.createElement('div'), app = document.createElement('div'), wait = (ms) => new Promise((ok) => setTimeout(ok, ms));
  const words = (what) => (typeof what === 'function' ? what(words) : String(what));  // 글 파일이 없는 쪽: 글 대신 키가 보인다
  app.id = 'app';
  app.simpleApplication = { sim: () => ({ t: words, tr: words, say: (node, text, shown = 'textContent') => { node[shown] = words(text); return node; } }) };
  document.body.append(body, app);
  const told = () => { const all = new Set(); return { subscribe: (one) => { all.add(one); return { unsubscribe: () => all.delete(one) }; }, next: (value) => { for (const one of all) one(value); } }; };
  const references = told(), urdf = '<robot><joint name="openarm_left_joint1" type="revolute"><child link="a"/><limit lower="-1" upper="1" effort="5"/></joint><joint name="tip" type="fixed"><child link="openarm_left_hand_tcp"/></joint><joint name="openarm_left_finger_joint1" type="prismatic"><child link="f"/><limit lower="0" upper="0.04" effort="5"/></joint></robot>';
  const state = { names: ['openarm_left_joint1', 'openarm_left_finger_joint1'], positions: [0, 0.02], efforts: [0, 0] }, still = [[1, 0, 0, 0], [0, 1, 0, 0], [0, 0, 1, 0.4], [0, 0, 0, 1]];
  body.style.cssText = 'width: 600px; height: 400px';
  let star = 'A', driving = false, down = false, goals = {};
  const host = {
    window, references, targetChanges: told(), reference: () => star, toast() {},
    router: { getSearchParams: () => new URLSearchParams(), replaceUpsertSearchParam() {} },
    onTopic: (name, callback) => { (topics[name] ??= []).push(callback); }, latest: (name) => ({ robot_description: { data: urdf }, joint_states: state })[name],
    urdfTransforms: () => new Map([['a', still], ['openarm_left_hand_tcp', still]]), urdfVisuals: () => [],
    async rpc(method, params) {
      sent.push(method.slice(8) + ' ' + star);
      if (down) throw new Error('gone');
      if (method === 'openarm/start') driving = true;
      if (method === 'openarm/stop') driving = false, goals = {};
      if (method === 'openarm/slide') goals = params.goals;
      return { driving, busy: driving, note: '', goals, runs: {}, plans: [], answers: [], unreachable: [] };
    },
  };
  const { main, menu, api } = (await import('/openarm_srf.js')).default.openarm(host), { factory: panel } = menu;
  body.append(main.factory, panel);
  main.connected(host, main.factory);
  menu.connected(host, panel);
  // 진짜 host 도 ★ 이 바뀌면 그 App 의 마지막 값을 다시 준다
  const hear = () => { for (const one of topics.joint_states) one(state); };
  const choose = (name) => { star = name; references.next(name); hear(); }, press = (css) => panel.querySelector(css).click();
  const slide = () => { const slider = panel.querySelector('input[type=range]'); slider.value = 0.5; slider.dispatchEvent(new Event('input', { bubbles: true })); };
  const move = () => { press('.move'); return wait(250); };  // 적어도 tick 하나까지
  const away = () => { main.disconnected(host, main.factory); menu.disconnected(host, panel); }, back = () => { main.connected(host, main.factory); menu.connected(host, panel); };
  // 탭의 손잡이: 공 (계획을 부탁한다) 과 손가락 (움직이기가 켜져 있으면 그리퍼가 간다)
  const canvas = main.factory.parts[0], point = (type, [x, y], buttons = 1) => canvas.dispatchEvent(new PointerEvent(type, { bubbles: true, pointerId: 1, buttons, clientX: x, clientY: y }));
  canvas.setPointerCapture = () => {};
  const handles = () => { const found = [], { left, top } = canvas.getBoundingClientRect(); for (let y = 0; y < 400; y += 5) for (let x = 0; x < 600; x += 5) { point('pointermove', [left + x, top + y], 0); if (canvas.style.cursor === 'grab') found.push([left + x, top + y]); } return found; };
  const hold = (at) => { point('pointerdown', at); point('pointermove', at); };
  const steps = {
    'every handle, let go': async () => { await move(); for (const at of handles()) hold(at), point('pointerup', at); await wait(250); },
    'every handle, let go after the tab was left': async () => { await move(); for (const at of handles()) { hold(at); away(); back(); point('pointerup', at); } await wait(250); },
    'every handle, let go after another App': async () => { await move(); const all = handles(); for (const at of all) { hold(at); choose('B'); point('pointerup', at); } await wait(250); },
    'a slider when the arms are not moved from here': async () => { slide(); await wait(250); },
    'move, slide': async () => { await move(); slide(); await wait(250); },
    'stop, then a slider': async () => { await move(); press('.halt'); slide(); await wait(250); },
    'another App stops them, and nothing goes to it': async () => { await move(); choose('B'); slide(); await wait(250); },
    'another App while the tabs are away': async () => { await move(); away(); choose('B'); await wait(250); back(); slide(); await wait(250); },
    'the ticks go on while the tabs are away': async () => { await move(); away(); await wait(250); back(); },
    'no answer: no ticks, no slider': async () => { await move(); down = true; await wait(250); sent.length = 0; slide(); await wait(250); },
    'the panel is taken off the page': async () => { await move(); panel.remove(); await wait(250); body.append(panel); },
  };
  await wait(100);  // 요소의 몸은 조금 뒤에 생긴다
  const got = {};
  for (const [name, step] of Object.entries(steps)) {
    down = false;
    choose('A');
    press('.halt');
    await wait(250);
    sent.length = 0;
    await step();
    got[name] = name.startsWith('every') ? [...new Set(sent)].sort() : sent.filter((one, i) => one !== sent[i - 1]);  // 몇 번인지는 시계가 정한다
  }
  return { got, driving: api.mover.driving };
};
const files = { '/t.html': '<!doctype html><body>', '/openarm_srf.js': js };
const server = createServer(async (request, response) => {
  const path = request.url.split('?')[0], html = path.endsWith('.html');
  const text = html ? files[path] : await readFile(files[path] ?? viz + '/artifacts/web' + path).catch(() => null);
  response.writeHead(text === null ? 404 : 200, { 'content-type': html ? 'text/html' : 'text/javascript' }).end(text);
}).listen(0, '127.0.0.1');
await new Promise((ok) => server.once('listening', ok));
const page = await open('http://127.0.0.1:' + server.address().port + '/t.html');
const { got, driving } = await page.evaluate('(' + PAGE + ')()');
await page.close();
server.close();
assert.deepEqual(got, {
  'every handle, let go': ['plan A', 'slide A', 'start A', 'tick A'],
  'every handle, let go after the tab was left': ['start A', 'tick A'],
  'every handle, let go after another App': ['start A', 'stop B', 'tick A'],
  'a slider when the arms are not moved from here': [],
  'move, slide': ['start A', 'tick A', 'slide A', 'tick A'],
  'stop, then a slider': ['start A', 'tick A', 'stop A'],
  'another App stops them, and nothing goes to it': ['start A', 'tick A', 'stop B'],  // B 를 받은 viewer 가 A 의 팔을 놓는다 (viz/web/arm_page.cpp 의 follow)
  'another App while the tabs are away': ['start A', 'tick A', 'stop B'],
  'the ticks go on while the tabs are away': ['start A', 'tick A'],
  'no answer: no ticks, no slider': [],
  'the panel is taken off the page': ['start A', 'tick A', 'stop A'],
});
assert.equal(driving, false);
assert.deepEqual(page.troubles.filter((one) => !one.includes('favicon')), []);
console.log('ok');
process.exit(0);

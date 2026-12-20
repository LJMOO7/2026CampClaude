// Run with node --test src/test/js/pather-keyboard.test.mjs
import {test} from 'node:test';
import assert from 'node:assert/strict';
import {readFileSync} from 'node:fs';
import vm from 'node:vm';

const script = readFileSync(new URL('../../main/deploy/pather.js', import.meta.url), 'utf8');

// Load the deployed page script with no network or OS keyboard access.
function page() {
  const events = new EventTarget();
  const element = {setAttribute() {}, addEventListener() {}, classList: {toggle() {}, contains() { return false; }}};
  const packets = [];
  const context = vm.createContext({
    window: events, addEventListener: events.addEventListener.bind(events),
    document: Object.assign(events, {getElementById: () => element, documentElement: {style: {setProperty() {}}}}),
    location: {hostname: 'localhost'}, innerWidth: 900, innerHeight: 600,
    performance: {now: () => 1000}, TextDecoder, TextEncoder,
    setTimeout() {}, clearTimeout() {}, setInterval() {}, clearInterval() {}, requestAnimationFrame() {},
    fetch: () => new Promise(() => {}),
    WebSocket: class {
      static OPEN = 1;
      readyState = 1;
      send(data) { packets.push(Buffer.from(data)); }
    }
  });
  vm.runInContext(script, context);
  vm.runInContext("canPublish = true; state.status = 'Ready'; lastSync = 1; clockOffset = 0;", context);
  const key = (type, code) => events.dispatchEvent(Object.assign(new Event(type), {code, key: code.slice(3)}));
  return {events, packets, key, context};
}

test('clock correction cannot put key releases or resume before the corresponding presses', () => {
  const {key, packets, context} = page();
  key('keydown', 'KeyV');
  key('keydown', 'KeyP');
  vm.runInContext('clockOffset = -200000;', context);
  key('keyup', 'KeyV');
  key('keydown', 'KeyX'); // ignored during freeze
  key('keydown', 'KeyP');
  assert.deepEqual(packets.map(p => p[1]), [5, 4, 5, 4]);
  for (const i of [0, 1]) assert.ok(packets[i + 2].readBigUInt64BE(3) > packets[i].readBigUInt64BE(3));
});

test('focus loss releases held keys and leaves unrelated keys alone', () => {
  const {key, events, packets} = page();
  key('keydown', 'KeyB');
  key('keydown', 'KeyW');
  key('keydown', 'ArrowDown');
  events.dispatchEvent(new Event('blur'));
  key('keyup', 'KeyW');
  assert.deepEqual(packets.map(p => p.toString('utf8', 13)), ['87|1', '87,264|2', 'blur|3']);
});

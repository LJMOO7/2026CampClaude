'use strict';

// Local NT4 client: shows the robot and the picked point, and sends the point you click.
// Picking works in every robot mode. Tap RB in teleop to start, then pick more points to queue them.
const byId = id => document.getElementById(id);
const base = '/SmartDashboard/';
const topics = new Map([
  ['Field/Robot', 'pose'], ['Field/Pather Route', 'route'], ['Field/Pather Next', 'next'],
  ['Pather/Target', 'target'], ['Pather/Queue', 'queue'], ['Pather/Status', 'status'],
  ['Drive/Input Source', 'source'], ['Drive/Locked', 'locked'],
  ['Operator/Enabled', 'operator'], ['swerve/Speed (ft per s)', 'speed'],
  ['Pather/Active', 'active'], ['Pather/Field', 'field'], ['Pather/Hitboxes Crescendo', 'hitboxesCrescendo'], ['Pather/Hitboxes Rebuilt', 'hitboxesRebuilt'], ['Pather/Zones Rebuilt', 'zonesRebuilt'], ['Pather/Hitboxes Reefscape', 'hitboxesReefscape'], ['Pather/Hitboxes Reefscape Soft', 'hitboxesReefscapeSoft'], ['Pather/Red', 'red'], ['Pather/Enabled', 'enabled']
].map(([name, key]) => [base + name, key]));
topics.set('/FMSInfo/FMSControlData', 'control');
const requestTopic = base + 'Pather/Request';
const fieldChoiceTopic = base + 'Pather/Field Choice';
const freezeTopic = base + 'Pather/Freeze';
const keysTopic = base + 'Pather/Keys';
const state = {};
let pending = null; // the last click, sent as soon as the connection is up
let socket, clockOffset, lastSync, canPublish = false, sentGame;
let connectionNote = 'Connecting to simulator';
let frozen = false; // P: the simulator is frozen

function connected() {
  return socket?.readyState === WebSocket.OPEN && canPublish && lastSync !== undefined &&
    typeof state.status === 'string';
}

// Writes to the page only when the value changed: on a phone every needless write redraws the whole field.
const written = new Map();
function setAttr(id, name, value) {
  const key = id + '|' + name;
  if (written.get(key) === value) return;
  written.set(key, value);
  byId(id).setAttribute(name, value);
}
function setText(id, value) {
  const key = id + '|text';
  if (written.get(key) === value) return;
  written.set(key, value);
  byId(id).textContent = value;
}

function marker(id, point) {
  const visible = point?.length >= 2 && point.every(Number.isFinite);
  setAttr(id, 'visibility', visible ? 'visible' : 'hidden');
  if (visible) setAttr(id, 'transform',
    'translate(' + point[0].toFixed(3) + ' ' + point[1].toFixed(3) + ') rotate(' + (point[2] || 0).toFixed(1) + ')');
}

// The field's size in metres: the game's real field once its image is shown.
let drawnQueue = '';
let FW = 16.541, FH = 8.069;

// Drawing happens once per screen frame (60 fps or whatever the display runs), not once per
// network message. The robot's marker glides toward its newest pose so it moves every frame
// even though the robot publishes at 50 Hz.
let turned = false;
let lastPose, poseAt = 0, velocity = [0, 0];
let dirty = true, shownPose, frameTime = performance.now(), animating = false;
function smoothPose(pose) {
  if (!(pose?.length >= 3) || !pose.every(Number.isFinite)) {
    shownPose = undefined;
    animating = false;
    return pose;
  }
  const now = performance.now();
  const dt = Math.min(0.1, (now - frameTime) / 1000);
  frameTime = now;
  // Packets over Wi-Fi arrive in bursts, so drawing each one as it lands stutters. Instead the marker
  // follows where the robot should be now (its newest pose carried forward at its newest speed) and
  // eases toward that, which stays smooth through a late or bunched-up packet without adding lag.
  if (pose !== lastPose) {
    const since = (now - poseAt) / 1000;
    if (lastPose && since > 0.004 && since < 0.3) {
      const v = [(pose[0] - lastPose[0]) / since, (pose[1] - lastPose[1]) / since];
      velocity = [velocity[0] * 0.6 + v[0] * 0.4, velocity[1] * 0.6 + v[1] * 0.4];
    } else if (since >= 0.3) velocity = [0, 0];
    lastPose = pose;
    poseAt = now;
  }
  const ahead = Math.min(0.1, (now - poseAt) / 1000);
  if ((now - poseAt) > 300) velocity = [0, 0];
  const goal = [pose[0] + velocity[0] * ahead, pose[1] + velocity[1] * ahead, pose[2]];
  if (!shownPose || Math.hypot(goal[0] - shownPose[0], goal[1] - shownPose[1]) > 2) {
    shownPose = goal.slice(); // first pose, or the robot was placed somewhere else
  } else {
    const k = 1 - Math.exp(-dt / 0.04);
    const turn = ((goal[2] - shownPose[2] + 540) % 360) - 180;
    shownPose = [shownPose[0] + (goal[0] - shownPose[0]) * k, shownPose[1] + (goal[1] - shownPose[1]) * k,
      shownPose[2] + turn * k];
  }
  animating = Math.abs(goal[0] - shownPose[0]) > 1e-3 || Math.abs(goal[1] - shownPose[1]) > 1e-3
    || Math.abs(goal[2] - shownPose[2]) > 0.05 || Math.hypot(velocity[0], velocity[1]) > 0.02 && now - poseAt < 300;
  return shownPose;
}

function frame() {
  if (dirty || animating) {
    dirty = false;
    render();
  }
  requestAnimationFrame(frame);
}
requestAnimationFrame(frame);

function render() {
  const redLeft = state.red === true;
  // Upright phone in full screen: the field is turned a quarter turn inside the drawing itself (not with CSS),
  // so the browser's own screen-to-field mapping stays right for taps.
  setAttr('field', 'viewBox', turned ? '0 0 ' + FH + ' ' + FW : '0 0 ' + FW + ' ' + FH);
  setAttr('world', 'transform', (turned ? 'translate(' + FH + ' 0) rotate(90) ' : '') + (redLeft
    ? 'translate(' + FW + ' 0) scale(-1 1)' : 'translate(0 ' + FH + ') scale(1 -1)'));
  const live = connected();
  if (live && pending) {
    const point = pending;
    pending = null;
    showField(); // tell the robot which field this page shows before the point, so it isn't wiped by the change
    request(point);
  }
  const pin = pending || (live && state.target?.length === 2 ? state.target : null);
  const driving = live && state.active;
  setText('connection', !live ? 'Offline' : state.enabled ? 'Teleop · RB drives' : 'Connected');
  byId('connection').classList.toggle('live', live);
  const waiting = socket?.readyState !== WebSocket.OPEN ? connectionNote
    : !canPublish ? 'Waiting for target channel' : 'Waiting for robot status';
  setText('status', !live
    ? waiting + (pending ? '. Point will be sent when connected.' : '. Click Reconnect if this stays.')
    : state.status);
  setText('inputs', live ? [state.source, state.operator ? 'Operator on' : 'Operator off',
      Number.isFinite(state.speed) ? state.speed.toFixed(1) + ' ft/s' : ''].filter(Boolean).join(' · ') : '');
  byId('status').classList.toggle('driving', !!driving);
  setText('coords', pin ? 'X ' + pin[0].toFixed(2) + '   Y ' + pin[1].toFixed(2) + ' m' : '');
  byId('clear').disabled = !pin;
  marker('robot', live ? smoothPose(state.pose) : null);
  marker('pin', pin);
  let queued = '';
  for (let i = 0; live && i + 1 < (state.queue?.length || 0); i += 2) {
    queued += '<rect x="-.425" y="-.425" width=".85" height=".85" rx=".08" transform="translate(' +
      state.queue[i] + ' ' + state.queue[i + 1] + ')"/>';
  }
  if (queued !== drawnQueue) byId('queue').innerHTML = drawnQueue = queued;
  const path = live && state.route;
  const points = [];
  for (let i = 0; i + 2 < path?.length; i += 3) points.push(path[i] + ',' + path[i + 1]);
  setAttr('route', 'points', points.join(' '));
  const later = [];
  const next = live && state.next;
  for (let i = 0; i + 2 < next?.length; i += 3) later.push(next[i] + ',' + next[i + 1]);
  setAttr('next', 'points', later.join(' '));
}

// NT4 uses a stream of MessagePack tuples [topic ID, server microseconds, type, value].
// We receive only numeric arrays, booleans, strings, and clock replies.
const decoder = new TextDecoder();
function readPackets(buffer, receive) {
  const view = new DataView(buffer);
  let pos = 0;
  function take(n) {
    pos += n;
    if (pos > buffer.byteLength) throw new Error('Incomplete NT4 message');
    return pos - n;
  }
  function string(n) {
    return decoder.decode(new Uint8Array(buffer, take(n), n));
  }
  function read() {
    const tag = view.getUint8(take(1));
    if (tag < 128) return tag;
    if (tag >= 224) return tag - 256;
    if (tag >= 0x90 && tag < 0xa0) return Array.from({length: tag - 0x90}, read);
    if (tag >= 0xa0 && tag < 0xc0) return string(tag - 0xa0);
    switch (tag) {
      case 0xc2: return false;
      case 0xc3: return true;
      case 0xca: return view.getFloat32(take(4));
      case 0xcb: return view.getFloat64(take(8));
      case 0xcc: return view.getUint8(take(1));
      case 0xcd: return view.getUint16(take(2));
      case 0xce: return view.getUint32(take(4));
      case 0xcf: return Number(view.getBigUint64(take(8)));
      case 0xd0: return view.getInt8(take(1));
      case 0xd1: return view.getInt16(take(2));
      case 0xd2: return view.getInt32(take(4));
      case 0xd3: return Number(view.getBigInt64(take(8)));
      case 0xd9: return string(view.getUint8(take(1)));
      case 0xda: return string(view.getUint16(take(2)));
      case 0xdb: return string(view.getUint32(take(4)));
      case 0xdc: return Array.from({length: view.getUint16(take(2))}, read);
      default: throw new Error('Unsupported NT4 message');
    }
  }
  while (pos < buffer.byteLength) receive(...read());
}

// Tell the robot which field the page shows, so the simulator's obstacles match it.
function sendFieldChoice(game) {
  if (!connected() || game === sentGame) return;
  sentGame = game;
  const text = new TextEncoder().encode(game);
  const bytes = new Uint8Array(13 + text.length + (text.length > 31 ? 1 : 0));
  const view = new DataView(bytes.buffer);
  // Four fields, publisher 2, timestamp (uint64), type 4 (string), the string.
  bytes.set([0x94, 2, 0xcf]);
  view.setBigUint64(3, BigInt(Math.round(performance.now() * 1000 + clockOffset)));
  bytes[11] = 4;
  let at = 12;
  if (text.length > 31) bytes[at++] = 0xd9, bytes[at++] = text.length;
  else bytes[at++] = 0xa0 + text.length;
  bytes.set(text, at);
  socket.send(bytes.slice(0, at + text.length));
}

// Clock sync can move backwards after P resumes simulation. NT discards updates older
// than the last one on the topic, so keep key presses and releases in timestamp order.
const lastTimestamp = new Map();
function nextTimestamp(pubuid) {
  const now = Math.round(performance.now() * 1000 + clockOffset);
  const timestamp = Math.max(now, (lastTimestamp.get(pubuid) || 0) + 1);
  lastTimestamp.set(pubuid, timestamp);
  return BigInt(timestamp);
}
function sendString(pubuid, textValue) {
  if (!connected()) return false;
  const text = new TextEncoder().encode(textValue);
  const head = text.length < 32 ? 1 : text.length < 256 ? 2 : text.length < 65536 ? 3 : 5;
  const bytes = new Uint8Array(12 + head + text.length);
  const view = new DataView(bytes.buffer);
  bytes.set([0x94, pubuid, 0xcf]);
  view.setBigUint64(3, nextTimestamp(pubuid));
  bytes[11] = 4;
  let at = 12;
  if (head === 1) bytes[at++] = 0xa0 + text.length;
  else if (head === 2) bytes[at++] = 0xd9, bytes[at++] = text.length;
  else if (head === 3) bytes[at++] = 0xda, view.setUint16(at, text.length), at += 2;
  else bytes[at++] = 0xdb, view.setUint32(at, text.length), at += 4;
  bytes.set(text, at);
  socket.send(bytes);
  return true;
}

// Publish a boolean (publisher 4): the simulator freeze.
function sendBool(pubuid, value) {
  if (socket?.readyState !== WebSocket.OPEN || lastSync === undefined) return false;
  const bytes = new Uint8Array(13);
  new DataView(bytes.buffer).setBigUint64(3, nextTimestamp(pubuid));
  bytes.set([0x94, pubuid, 0xcf], 0);
  bytes[11] = 0;
  bytes[12] = value ? 0xc3 : 0xc2;
  socket.send(bytes);
  return true;
}

function sendDoubles(pubuid, point) {
  if (!connected()) return false;
  const bytes = new Uint8Array(13 + 9 * point.length);
  const view = new DataView(bytes.buffer);
  // Four fields, the publisher, timestamp (uint64), type 17 (double[]), fixarray.
  bytes.set([0x94, pubuid, 0xcf]);
  view.setBigUint64(3, BigInt(Math.round(performance.now() * 1000 + clockOffset)));
  bytes.set([17, 0x90 + point.length], 11);
  point.forEach((v, i) => {
    bytes[13 + i * 9] = 0xcb;
    view.setFloat64(14 + i * 9, v);
  });
  socket.send(bytes);
  return true;
}
function request(point) { sendDoubles(1, point); }

function selectPoint(point) {
  pending = point;
  render();
}
// Where a tap landed, in field metres.
function fieldPoint(event) {
  const {x, y} = new DOMPoint(event.clientX, event.clientY).matrixTransform(byId('world').getScreenCTM().inverse());
  return [x, y];
}
byId('clear').onclick = () => selectPoint([]);
byId('field').onclick = event => {
  const [x, y] = fieldPoint(event);
  if (x >= 0 && x <= FW && y >= 0 && y <= FH) selectPoint([x, y]);
};

let retry, timer;
function connect() {
  clearInterval(timer);
  clearTimeout(retry);
  if (socket) {
    socket.onmessage = socket.onclose = socket.onopen = null;
    socket.close();
  }
  canPublish = false;
  lastTimestamp.clear();
  sentGame = undefined;
  lastSync = undefined;
  for (const key of Object.keys(state)) delete state[key];
  render();
  const ids = new Map();
  const host = !location.hostname || location.hostname === 'localhost' ? '127.0.0.1' : location.hostname;
  socket = new WebSocket('ws://' + host + ':5810/nt/FieldPicker',
                         'v4.1.networktables.first.wpi.edu');
  socket.binaryType = 'arraybuffer';
  retry = setTimeout(connect, 5000);
  function sync() {
    // NT4 clock request [-1, 0, 2, local microseconds].
    const ping = new Uint8Array(13);
    ping.set([0x94, 0xff, 0, 2, 0xcf]);
    new DataView(ping.buffer).setBigUint64(5, BigInt(Math.round(performance.now() * 1000)));
    socket.send(ping);
  }
  socket.onopen = () => {
    clearTimeout(retry);
    socket.send(JSON.stringify([
      {method: 'subscribe', params: {topics: [...topics.keys()], subuid: 1, options: {periodic: 1 / 60}}},
      {method: 'publish', params: {name: requestTopic, type: 'double[]', pubuid: 1, properties: {}}},
      {method: 'publish', params: {name: fieldChoiceTopic, type: 'string', pubuid: 2, properties: {}}},
      {method: 'publish', params: {name: freezeTopic, type: 'boolean', pubuid: 4, properties: {}}},
      {method: 'publish', params: {name: keysTopic, type: 'string', pubuid: 5, properties: {}}}
    ]));
    sync();
    const opened = performance.now();
    timer = setInterval(() => {
      if (document.hidden) return; // background tabs run timers slowly; reconnect on return
      if (!connected() && performance.now() - opened > 9000) connect();
      else if (socket.readyState === WebSocket.OPEN) sync();
    }, 1000);
  };
  socket.onmessage = ({data}) => {
    if (typeof data === 'string') {
      for (const {method, params} of JSON.parse(data)) {
        if (method === 'announce') {
          if (topics.has(params.name)) ids.set(params.id, topics.get(params.name));
          if (params.name === requestTopic && params.pubuid === 1) canPublish = params.type === 'double[]';
        } else if (method === 'unannounce') {
          delete state[ids.get(params.id)];
          ids.delete(params.id);
          if (params.name === requestTopic) canPublish = false;
        }
      }
    } else {
      readPackets(data, (id, timestamp, type, value) => {
        if (id === -1) {
          lastSync = performance.now();
          clockOffset = timestamp - (value + lastSync * 1000) / 2;
        } else if (ids.has(id)) {
          state[ids.get(id)] = value;
        }
      });
    }
    dirty = true; // drawn once per screen frame, see frame()
  };
  socket.onclose = event => {
    held.clear(); sentKeys = null;
    setFrozen(false, true); // the robot lets go of a freeze when this page goes away
    connectionNote = 'Reconnecting (' + event.code + ')';
    clearTimeout(retry);
    clearInterval(timer);
    canPublish = false;
    lastSync = undefined;
    for (const key of Object.keys(state)) delete state[key];
    render();
    retry = setTimeout(connect, 1000);
  };
}

byId('reconnect').onclick = connect;
byId('reload').onclick = () => {
  const url = new URL(location.href);
  url.searchParams.set('r', Date.now()); // a new address, so the browser fetches the page and script fresh
  location.replace(url);
};
document.addEventListener('visibilitychange', () => {
  if (!document.hidden && !connected()) connect();
});
window.addEventListener('pageshow', event => {
  if (event.persisted) connect();
});
connect();

// The field graphic: the same renders Elastic and AdvantageScope draw. Until you pick one, it starts
// on the field game set on the robot's Elastic layout (Pather/Field).
let games = {};
let shownGame;
function showField() {
  const stored = localStorage.getItem('patherField');
  const pick = new URLSearchParams(location.search).get('field') || (games[stored] ? stored : null);
  const game = pick || state.field || 'Rebuilt (No Fuel)';
  byId('game').value = games[game] ? game : '';
  const info = games[game];
  if (pick || state.field) sendFieldChoice(game); // not before the robot has said which field it is on
  if (game === shownGame) return;
  shownGame = game;
  drawnBoxes = undefined; // the hitboxes belong to the field shown: clear the old field's now
  byId('hitboxes').innerHTML = '';
  byId('softBoxes').innerHTML = '';
  drawnSoft = undefined;
  drawnSoftKey = undefined;
  const image = byId('fieldImage');
  byId('art').setAttribute('visibility', info ? 'hidden' : 'visible');
  image.setAttribute('visibility', info ? 'visible' : 'hidden');
  const scale = info ? info.w / (info.right - info.left) : 1; // metres per image pixel
  FW = info ? info.w : 16.541;
  FH = info ? (info.bottom - info.top) * scale : 8.069;
  render();
  if (!info) return;
  const sx = scale, sy = scale;
  image.setAttribute('href', 'pather-fields/' + info.image);
  image.setAttribute('width', info.width);
  image.setAttribute('height', info.height);
  image.setAttribute('transform', 'translate(0 ' + FH + ') scale(1 -1) translate(' +
    (-info.left * sx) + ' ' + (-info.top * sy) + ') scale(' + sx + ' ' + sy + ')');
}
fetch('pather-fields/fields.json').then(r => r.json()).then(data => {
  games = data;
  const box = byId('game');
  const order = ['Rebuilt', 'Rebuilt (No Fuel)', 'Reefscape', 'Crescendo', 'Charged Up'];
  box.innerHTML = [...order.filter(g => games[g]), ...Object.keys(games).filter(g => !order.includes(g))].map(g => '<option value="' + g + '">' + g + '</option>').join('');
  box.addEventListener('change', () => { localStorage.setItem('patherField', box.value); shownGame = undefined; showField(); });
  showField();
}).catch(() => {});
setInterval(showField, 500);

// The obstacles the planner avoids on the field shown, drawn in red over it (the robot publishes each game's).
let drawnBoxes, drawnSoft, drawnSoftKey;
setInterval(() => {
  const h = /^Crescendo/.test(shownGame || '') ? state.hitboxesCrescendo
    : /^Rebuilt/.test(shownGame || '') ? state.hitboxesRebuilt
    : /^Reefscape/.test(shownGame || '') ? state.hitboxesReefscape : [];
  if (h === drawnBoxes) return;
  drawnBoxes = h;
  // One outline round the whole obstacle: the shapes are stroked first, then filled over their own
  // inner edges, so where shapes overlap (a speaker is three boxes) only the outer edge shows.
  let edge = '', fill = '';
  for (let i = 0; h && i + 5 < h.length; i += 6) {
    const turn = 'translate(' + h[i] + ' ' + h[i + 1] + ') rotate(' + h[i + 4] + ')';
    let shape;
    if (h[i + 5] === 6) { // a regular hexagon: h[i + 2] is the centre-to-corner distance
      const r = h[i + 2];
      let pts = '';
      for (let k = 0; k < 6; k++) pts += (r * Math.cos(k * Math.PI / 3)) + ',' + (r * Math.sin(k * Math.PI / 3)) + ' ';
      shape = '<polygon points="' + pts + '" transform="' + turn + '"/>';
    } else {
      shape = '<rect x="' + (-h[i + 2]) + '" y="' + (-h[i + 3]) + '" width="' + 2 * h[i + 2] + '" height="' + 2 * h[i + 3] +
        '" transform="' + turn + '"/>';
    }
    edge += shape;
    fill += shape;
  }
  const svg = '<g opacity=".4"><g fill="#ff6b6b" stroke="#ff6b6b" stroke-width=".06">' + edge +
    '</g><g fill="#ff4d4d" stroke="none">' + fill + '</g></g>';
  byId('hitboxes').innerHTML = svg;
}, 250);

// The yellow zones (trenches and towers) where the bot must be squared up to the field.
let drawnZones;
setInterval(() => {
  const z = /^Rebuilt/.test(shownGame || '') ? state.zonesRebuilt : undefined;
  if (z === drawnZones) return;
  drawnZones = z;
  let svg = '';
  for (let i = 0; z && i + 4 < z.length; i += 5) {
    const [x1, y1, x2, y2, r] = z.slice(i, i + 5);
    svg += r > 0
      ? '<line x1="' + x1 + '" y1="' + y1 + '" x2="' + x2 + '" y2="' + y2 + '" stroke-width="' + 2 * r + '" stroke-linecap="round"/>'
      : '<rect x="' + x1 + '" y="' + y1 + '" width="' + (x2 - x1) + '" height="' + (y2 - y1) + '"/>';
  }
  byId('squareZones').innerHTML = '<g fill="#ffd400" fill-opacity=".22" stroke="#ffd400" stroke-opacity=".7" stroke-width=".04">' +
    svg.replace(/<line /g, '<line stroke="#ffd400" stroke-opacity=".22" ') + '</g>';
}, 250);

// Places the robot may drive through but routes avoid (Reefscape's barges), in orange.
setInterval(() => {
  // Two barges, blue's first: a red robot keeps out of blue's, a blue robot out of red's.
  const all = /^Reefscape/.test(shownGame || '') ? state.hitboxesReefscapeSoft : undefined;
  const key = all && all.length >= 12 ? (state.red ? 0 : 1) : -1;
  if (all === drawnSoft && key === drawnSoftKey) return;
  drawnSoft = all;
  drawnSoftKey = key;
  const h = key < 0 ? undefined : all.slice(key * 6, key * 6 + 6);
  let svg = '';
  for (let i = 0; h && i + 5 < h.length; i += 6) {
    svg += '<rect x="' + (-h[i + 2]) + '" y="' + (-h[i + 3]) + '" width="' + 2 * h[i + 2] + '" height="' + 2 * h[i + 3] +
      '" transform="translate(' + h[i] + ' ' + h[i + 1] + ') rotate(' + h[i + 4] + ')"/>';
  }
  byId('softBoxes').innerHTML = svg;
}, 250);


// ---- Freeze the simulator with P ----
// The page publishes Pather/Freeze; in simulation the robot code pauses its clock while it is true.
// P is ignored while typing.
function setFrozen(on, quiet) {
  if (on === frozen) return;
  frozen = on;
  if (!quiet && !sendBool(4, on)) frozen = !on; // not connected: nothing to freeze
  const note = byId('freezeNote');
  note.textContent = frozen ? '❄ Simulator frozen · press P to resume' : 'P freezes the simulator';
  note.classList.toggle('frozen', frozen);
}
setFrozen(true, true); setFrozen(false, true); // writes the idle text
document.addEventListener('keydown', e => {
  if (e.repeat || e.ctrlKey || e.metaKey || e.altKey || e.key.toLowerCase() !== 'p') return;
  const t = e.target;
  if (typing(t)) return;
  e.preventDefault();
  setFrozen(!frozen);
});
addEventListener('pagehide', () => { if (frozen) sendBool(4, false); });

// ---- Drive from this page ----
// Send the documented driver keys as GLFW codes. Leave unrelated shortcuts to the browser.
function glfwKey(code) {
  if (/^Key[WASDQEJLFGZXCVRT]$/.test(code)) return code.charCodeAt(3);
  return {ArrowRight: 262, ArrowLeft: 263, ArrowDown: 264, ArrowUp: 265, Enter: 257, NumpadEnter: 257}[code] || 0;
}
const held = new Set();
let sentKeys = null, keySeq = 0;
function sendKeys(force) {
  // Idle focus must yield the physical driver's joystick (including RB). Keep
  // the heartbeat distinct from blur so Return's enable override stays alive.
  const text = held.size ? [...held].sort((a, b) => a - b).join(',') : 'idle';
  // The number on the end makes every message different: the server drops a message that repeats the last
  // one, and the robot reads silence as "page not focused".
  if (text !== sentKeys || force) { if (sendString(5, text + '|' + (++keySeq))) sentKeys = text; }
}
// Only a text box swallows the keys. A dropdown that was just used keeps focus and would otherwise block them.
const typing = t => t && (/^(INPUT|TEXTAREA)$/.test(t.tagName) || t.isContentEditable);
byId('game').addEventListener('change', () => byId('game').blur());
document.addEventListener('keydown', e => {
  const k = glfwKey(e.code);
  if (!k || e.ctrlKey || e.metaKey || e.altKey || typing(e.target)) return;
  e.preventDefault(); // arrow keys would otherwise scroll the page
  if (e.repeat || frozen) return;
  held.add(k);
  sendKeys(false);
});
document.addEventListener('keyup', e => { if (held.delete(glfwKey(e.code))) sendKeys(false); });
function releaseKeys() {
  held.clear();
  sentKeys = null;
  sendString(5, 'blur|' + (++keySeq));
}
addEventListener('blur', releaseKeys);
addEventListener('pagehide', releaseKeys);
document.addEventListener('visibilitychange', () => { if (document.hidden) releaseKeys(); });
document.addEventListener('focusin', e => {
  if (typing(e.target) && held.size) { held.clear(); sendKeys(false); }
});
setInterval(() => { if (document.hasFocus() && !document.hidden) sendKeys(true); }, 100);

// Full screen for the field. Browsers without element fullscreen (iPhone Safari) get a page-filling layout instead.
(() => {
  const stage = byId('stage'), button = byId('fullscreen');
  const real = () => document.fullscreenElement || document.webkitFullscreenElement;
  const apply = on => {
    stage.classList.toggle('full', on && !real());
    turned = on && innerHeight > innerWidth;
    stage.classList.toggle('turned', turned);
    render();
    document.body.classList.toggle('noscroll', on);
    button.textContent = on ? '✕' : '⛶';
    button.title = on ? 'Exit full screen' : 'Full screen';
  };
  button.addEventListener('click', async () => {
    const on = !(real() || stage.classList.contains('full'));
    if (!on) {
      if (real()) await (document.exitFullscreen || document.webkitExitFullscreen).call(document);
      apply(false);
      return;
    }
    const request = stage.requestFullscreen || stage.webkitRequestFullscreen;
    try {
      if (request) await request.call(stage);
      apply(true);
    } catch (e) {
      apply(true); // refused: fill the page instead
    }
  });
  const size = () => {
    document.documentElement.style.setProperty('--vw', innerWidth + 'px');
    document.documentElement.style.setProperty('--vh', innerHeight + 'px');
    if (real() || stage.classList.contains('full') || stage.classList.contains('turned')) apply(true);
  };
  addEventListener('resize', size);
  addEventListener('orientationchange', () => setTimeout(size, 150));
  size();
  const sync = () => apply(!!real());
  document.addEventListener('fullscreenchange', sync);
  document.addEventListener('webkitfullscreenchange', sync);
  document.addEventListener('keydown', e => { if (e.key === 'Escape' && stage.classList.contains('full')) apply(false); });
})();

'use strict';

// Local NT4 client: shows the robot and the picked point, and sends the point you click.
// Picking works in every robot mode and never moves the robot. Driving happens only while RB is
// held on the driver controller in teleop (see DriverPather).
const byId = id => document.getElementById(id);
const base = '/SmartDashboard/';
const topics = new Map([
  ['Field/Robot', 'pose'], ['Field/Pather Route', 'route'], ['Field/Pather Next', 'next'],
  ['Pather/Target', 'target'], ['Pather/Queue', 'queue'], ['Pather/Status', 'status'],
  ['Drive/Input Source', 'source'], ['Drive/Locked', 'locked'],
  ['Operator/Enabled', 'operator'], ['swerve/Speed (ft per s)', 'speed'],
  ['Pather/Active', 'active'], ['Pather/Batch', 'batch'], ['Pather/Paths', 'paths'], ['Pather/Sim Route', 'simRoute'], ['Pather/Reports Saved', 'savedCount'], ['Pather/Field', 'field'], ['Pather/Hitboxes Crescendo', 'hitboxesCrescendo'], ['Pather/Hitboxes Rebuilt', 'hitboxesRebuilt'], ['Pather/Zones Rebuilt', 'zonesRebuilt'], ['Pather/Hitboxes Reefscape', 'hitboxesReefscape'], ['Pather/Hitboxes Reefscape Soft', 'hitboxesReefscapeSoft'], ['Pather/Red', 'red'], ['Pather/Enabled', 'enabled']
].map(([name, key]) => [base + name, key]));
topics.set('/FMSInfo/FMSControlData', 'control');
const requestTopic = base + 'Pather/Request';
const fieldChoiceTopic = base + 'Pather/Field Choice';
const reportTopic = base + 'Pather/Report';
const freezeTopic = base + 'Pather/Freeze';
const keysTopic = base + 'Pather/Keys';
const simRequestTopic = base + 'Pather/Sim Request';
const batchTopic = base + 'Pather/Batch Cmd';
const simDriveTopic = base + 'Pather/Sim Drive';
const state = {};
let pending = null; // the last click, sent as soon as the connection is up
let socket, clockOffset, lastSync, canPublish = false, sentGame;
let connectionNote = 'Connecting to simulator';
let fix = null; // Wrong path? Fix it: {pose, targets, planned, pts, tool, drag}
let sim = null; // the Run simulator session, see below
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
  const view = byId('view').value;
  const redLeft = view === 'auto' ? state.red : view === 'red';
  // Upright phone in full screen: the field is turned a quarter turn inside the drawing itself (not with CSS),
  // so the browser's own screen-to-field mapping stays right for taps.
  setAttr('field', 'viewBox', turned ? '0 0 ' + FH + ' ' + FW : '0 0 ' + FW + ' ' + FH);
  setAttr('world', 'transform', (turned ? 'translate(' + FH + ' 0) rotate(90) ' : '') + (redLeft
    ? 'translate(' + FW + ' 0) scale(-1 1)' : 'translate(0 ' + FH + ') scale(1 -1)'));
  if (sim) simDrawTargets(); // keep the numbers upright when the view flips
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
  byId('fixStart').disabled = !(live && state.route?.length >= 6) || !!fix || !!sim;
  byId('simStart').disabled = !!fix || !!sim; // never greyed out for lack of data: clicking says what is missing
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

// Publish a string (publisher 3). The robot's DriverPather appends each report to a file.
function sendString(pubuid, textValue) {
  if (!connected()) return false;
  const text = new TextEncoder().encode(textValue);
  const head = text.length < 32 ? 1 : text.length < 256 ? 2 : text.length < 65536 ? 3 : 5;
  const bytes = new Uint8Array(12 + head + text.length);
  const view = new DataView(bytes.buffer);
  bytes.set([0x94, pubuid, 0xcf]);
  view.setBigUint64(3, BigInt(Math.round(performance.now() * 1000 + clockOffset)));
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
  new DataView(bytes.buffer).setBigUint64(3, BigInt(Math.round(performance.now() * 1000 + clockOffset)));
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

byId('view').onchange = render;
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
  if (sim) return;
  if (fix) return fixClick(event);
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
      {method: 'publish', params: {name: reportTopic, type: 'string', pubuid: 3, properties: {}}},
      {method: 'publish', params: {name: freezeTopic, type: 'boolean', pubuid: 4, properties: {}}},
      {method: 'publish', params: {name: keysTopic, type: 'string', pubuid: 5, properties: {}}},
      {method: 'publish', params: {name: simRequestTopic, type: 'double[]', pubuid: 6, properties: {}}},
      {method: 'publish', params: {name: batchTopic, type: 'string', pubuid: 9, properties: {}}},
      {method: 'publish', params: {name: simDriveTopic, type: 'double[]', pubuid: 7, properties: {}}},
      {method: 'publish', params: {name: base + 'Pather/Sim Curve', type: 'double[]', pubuid: 8, properties: {}}}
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


// ---- Wrong path? Fix it ----
// Freezes the route the planner drew, lets you drag it where it should have gone, and saves the
// start, targets, planned route and your corrected route. The robot appends each one to
// training/pather-corrections.jsonl (and the browser keeps a copy) for tuning the planner later.
// (fix is declared at the top of the file)
const FIX_SPACING = 0.8;

function fixPoint(event) {
  return fieldPoint(event);
}

function decimate(planned) {
  const out = [planned[0]];
  let along = 0;
  for (let i = 1; i < planned.length; i++) {
    along += Math.hypot(planned[i][0] - planned[i - 1][0], planned[i][1] - planned[i - 1][1]);
    if (along >= FIX_SPACING && i < planned.length - 1) { out.push(planned[i]); along = 0; }
  }
  out.push(planned[planned.length - 1]);
  return out;
}

function fixDraw() {
  const line = fix.pts.map(p => p[0] + ',' + p[1]).join(' ');
  byId('fixLine').setAttribute('points', line);
  byId('fixPlanned').setAttribute('points', fix.planned.map(p => p[0] + ',' + p[1]).join(' '));
  const handles = byId('fixHandles');
  handles.innerHTML = '';
  fix.pts.forEach((p, i) => {
    const c = document.createElementNS('http://www.w3.org/2000/svg', 'circle');
    c.setAttribute('cx', p[0]); c.setAttribute('cy', p[1]);
    const end = i === 0 || i === fix.pts.length - 1;
    c.setAttribute('r', end ? .17 : .14);
    c.setAttribute('fill', end ? '#ffda59' : '#ffffff');
    c.dataset.i = i;
    c.addEventListener('pointerdown', event => {
      event.stopPropagation();
      if (fix.tool === 'delete') {
        if (!end) { fix.pts.splice(i, 1); fixDraw(); }
      } else if (fix.tool === 'drag' && i > 0) { // the start is where the robot was
        fix.drag = i;
        c.setPointerCapture(event.pointerId);
      }
    });
    c.addEventListener('pointermove', event => {
      if (fix?.drag !== i) return;
      const [x, y] = fixPoint(event);
      fix.pts[i] = [Math.max(0, Math.min(FW, x)), Math.max(0, Math.min(FH, y))];
      c.setAttribute('cx', fix.pts[i][0]); c.setAttribute('cy', fix.pts[i][1]);
      byId('fixLine').setAttribute('points', fix.pts.map(q => q[0] + ',' + q[1]).join(' '));
    });
    c.addEventListener('pointerup', () => { if (fix) fix.drag = null; });
    handles.appendChild(c);
  });
}

function fixTool(tool) {
  fix.tool = tool;
  for (const [id, t] of [['toolDrag', 'drag'], ['toolAdd', 'add'], ['toolDelete', 'delete']]) {
    byId(id).classList.toggle('on', t === tool);
  }
  byId('fixHelp').textContent = {drag: 'Drag the dots to move the line.',
    add: 'Click the field to add a dot on the line, then drag it.',
    delete: 'Click a white dot to remove it.'}[tool];
}

function fixClick(event) {
  if (fix.tool !== 'add') return;
  const [x, y] = fixPoint(event);
  let best = 0, bestDistance = Infinity;
  for (let i = 0; i + 1 < fix.pts.length; i++) { // insert in the nearest segment
    const [ax, ay] = fix.pts[i], [bx, by] = fix.pts[i + 1];
    const t = Math.max(0, Math.min(1, ((x - ax) * (bx - ax) + (y - ay) * (by - ay)) / (((bx - ax) ** 2 + (by - ay) ** 2) || 1)));
    const d = Math.hypot(x - (ax + t * (bx - ax)), y - (ay + t * (by - ay)));
    if (d < bestDistance) { bestDistance = d; best = i + 1; }
  }
  fix.pts.splice(best, 0, [x, y]);
  fixTool('drag');
  fixDraw();
}

function fixOpen() {
  const route = state.route, planned = [];
  for (let i = 0; i + 2 < route.length; i += 3) planned.push([route[i], route[i + 1]]);
  const targets = [];
  if (state.target?.length === 2) targets.push(state.target.slice());
  for (let i = 0; i + 1 < (state.queue?.length || 0); i += 2) targets.push([state.queue[i], state.queue[i + 1]]);
  fix = {pose: state.pose?.slice(0, 3), targets, planned, pts: decimate(planned).map(p => p.slice()), tool: 'drag', drag: null,
    game: byId('game').value || state.field, red: !!state.red, next: state.next?.slice()};
  byId('fix').setAttribute('visibility', 'visible');
  byId('fixBar').hidden = false;
  byId('field').classList.add('fixing');
  byId('fixSaved').textContent = '';
  byId('fixNote').value = '';
  fixTool('drag');
  fixDraw();
}

function fixClose() {
  stopGhosts();
  fix = null;
  byId('fix').setAttribute('visibility', 'hidden');
  byId('fixBar').hidden = true;
  byId('field').classList.remove('fixing');
  dirty = true;
}

byId('fixStart').onclick = fixOpen;
byId('fixCancel').onclick = fixClose;
byId('toolDrag').onclick = () => fixTool('drag');
byId('toolAdd').onclick = () => fixTool('add');
byId('toolDelete').onclick = () => fixTool('delete');
byId('fixReset').onclick = () => { fix.pts = decimate(fix.planned).map(p => p.slice()); fixDraw(); };
byId('fixSave').onclick = () => {
  const r = v => Math.round(v * 100) / 100;
  const report = {version: 1, time: new Date().toISOString(), game: fix.game, redAlliance: fix.red,
    robot: fix.pose?.map(r), targets: fix.targets.map(t => t.map(r)),
    planned: fix.planned.map(p => p.map(r)), corrected: fix.pts.map(p => p.map(r)),
    next: fix.next ? Array.from({length: Math.floor(fix.next.length / 3)}, (_, i) => [r(fix.next[3 * i]), r(fix.next[3 * i + 1])]) : [],
    note: byId('fixNote').value.trim()};
  const kept = JSON.parse(localStorage.getItem('patherCorrections') || '[]');
  kept.push(report);
  localStorage.setItem('patherCorrections', JSON.stringify(kept)); // browser copy
  const before = state.savedCount || 0;
  const sent = sendString(3, JSON.stringify(report));
  byId('fixSaved').textContent = sent ? 'Saved (' + kept.length + ' in this browser; sent to the robot)' : 'Saved in this browser only (not connected)';
  setTimeout(() => {
    const note = sent && (state.savedCount || 0) > before ? 'Saved on the robot · #' + state.savedCount : byId('fixSaved').textContent;
    runGhosts(() => { // test the corrected path, then leave edit mode when both bots have arrived
      byId('fixSaved').textContent = note + ' · ' + byId('fixSaved').textContent;
      setTimeout(fixClose, 4000);
    });
  }, 700);
};

// Test run: a fake robot drives the corrected line (white) and another the planner's (orange) at the
// same speed, so you can see which is better. Each disappears when it reaches the end.
const GHOST_SPEED = 3.0; // m/s, about what the robot reaches on these routes
let ghostFrame = null, ghostDone = null;

function lineLength(pts) {
  let l = 0;
  for (let i = 1; i < pts.length; i++) l += Math.hypot(pts[i][0] - pts[i - 1][0], pts[i][1] - pts[i - 1][1]);
  return l;
}

function pointAt(pts, d) {
  for (let i = 1; i < pts.length; i++) {
    const seg = Math.hypot(pts[i][0] - pts[i - 1][0], pts[i][1] - pts[i - 1][1]);
    if (d <= seg || i === pts.length - 1) {
      const t = seg ? Math.min(1, d / seg) : 1;
      return [pts[i - 1][0] + (pts[i][0] - pts[i - 1][0]) * t, pts[i - 1][1] + (pts[i][1] - pts[i - 1][1]) * t,
        Math.atan2(pts[i][1] - pts[i - 1][1], pts[i][0] - pts[i - 1][0]) * 180 / Math.PI];
    }
    d -= seg;
  }
}

function ghostMarkup(color) {
  return '<rect x="-.425" y="-.425" width=".85" height=".85" rx=".08" fill="#0d1219" fill-opacity=".85" stroke="' + color +
    '" stroke-width=".06"/><path d="M-.2 -.24 L.3 0 L-.2 .24 L-.08 0Z" fill="' + color + '"/>';
}

const GHOST_ACCEL = 4.0, GHOST_LATERAL = 5.0; // m/s^2 along and across the route

// How a robot would drive the line: up to GHOST_SPEED, slowing for tight turns, starting and ending at rest.
function profile(pts) {
  const d = densify(pts), n = d.length, s = [0], v = new Array(n).fill(GHOST_SPEED);
  for (let i = 1; i < n; i++) s[i] = s[i - 1] + Math.hypot(d[i][0] - d[i - 1][0], d[i][1] - d[i - 1][1]);
  for (let i = 1; i < n - 1; i++) {
    const a = d[Math.max(0, i - 5)], b = d[i], c = d[Math.min(n - 1, i + 5)];
    let turn = Math.abs(Math.atan2(c[1] - b[1], c[0] - b[0]) - Math.atan2(b[1] - a[1], b[0] - a[0]));
    if (turn > Math.PI) turn = 2 * Math.PI - turn;
    const arc = Math.hypot(b[0] - a[0], b[1] - a[1]) + Math.hypot(c[0] - b[0], c[1] - b[1]);
    const k = arc > 1e-6 ? turn / (arc / 2) : 0;
    if (k > 1e-3) v[i] = Math.min(v[i], Math.max(0.8, Math.sqrt(GHOST_LATERAL / k)));
  }
  v[0] = 0; v[n - 1] = 0;
  for (let i = 1; i < n; i++) v[i] = Math.min(v[i], Math.sqrt(v[i - 1] ** 2 + 2 * GHOST_ACCEL * (s[i] - s[i - 1])));
  for (let i = n - 2; i >= 0; i--) v[i] = Math.min(v[i], Math.sqrt(v[i + 1] ** 2 + 2 * GHOST_ACCEL * (s[i + 1] - s[i])));
  const t = [0];
  for (let i = 1; i < n; i++) t[i] = t[i - 1] + 2 * (s[i] - s[i - 1]) / Math.max(1e-3, v[i] + v[i - 1]);
  return {length: s[n - 1], time: t[n - 1], at(time) {
    let lo = 0, hi = n - 1;
    while (hi - lo > 1) { const m = (lo + hi) >> 1; if (t[m] <= time) lo = m; else hi = m; }
    const f = t[hi] > t[lo] ? (time - t[lo]) / (t[hi] - t[lo]) : 0;
    const e = d[Math.min(n - 1, hi + 2)], b = d[Math.max(0, lo - 2)];
    return [d[lo][0] + (d[hi][0] - d[lo][0]) * f, d[lo][1] + (d[hi][1] - d[lo][1]) * f,
      Math.atan2(e[1] - b[1], e[0] - b[0]) * 180 / Math.PI];
  }};
}

let ghostOut = 'fixSaved';
// specs: [{pts, color, name}] (the first is "yours"/"improved"), default the fix tool's two lines.
function runGhosts(done, specs, out, rate) {
  stopGhosts();
  ghostDone = done;
  ghostOut = out || 'fixSaved';
  const runs = (specs || [{pts: fix.pts, color: '#ffffff', name: 'Yours'}, {pts: fix.planned, color: '#ff8a5c', name: 'Planner'}])
    .map(r => ({...r, prof: profile(r.pts), el: null}));
  const holder = byId('ghosts');
  holder.innerHTML = '';
  for (const r of runs) {
    r.el = document.createElementNS('http://www.w3.org/2000/svg', 'g');
    r.el.innerHTML = ghostMarkup(r.color);
    holder.appendChild(r.el);
  }
  let elapsed = 0, last = performance.now();
  const step = now => {
    if (!frozen) elapsed += Math.min(0.1, (now - last) / 1000) * (rate || 1); // P freezes the test run too
    last = now;
    let active = 0;
    for (const r of runs) {
      if (!r.el) continue;
      if (elapsed >= r.prof.time) { r.el.remove(); r.el = null; continue; } // reached: remove the fake bot
      const [x, y, a] = r.prof.at(elapsed);
      r.el.setAttribute('transform', 'translate(' + x + ' ' + y + ') rotate(' + a + ')');
      active++;
    }
    if (active) ghostFrame = requestAnimationFrame(step);
    else { ghostFrame = null; finishGhosts(runs); }
  };
  ghostFrame = requestAnimationFrame(step);
}

function finishGhosts(runs) {
  const [mine, other] = runs;
  const t = r => r.prof.time.toFixed(1) + ' s (' + r.prof.length.toFixed(1) + ' m)';
  const dt = other ? other.prof.time - mine.prof.time : 0;
  if (!other) byId(ghostOut).textContent = mine.name + ' ' + t(mine) + (byId('simInfo').dataset.problems ? ' · ' + byId('simInfo').dataset.problems : '');
  else byId(ghostOut).textContent = mine.name + ' ' + t(mine) + ' · ' + other.name + ' ' + t(other) +
    (dt > 0.05 ? ' · ' + mine.name.toLowerCase() + ' is ' + dt.toFixed(1) + ' s faster'
      : dt < -0.05 ? ' · ' + mine.name.toLowerCase() + ' is ' + (-dt).toFixed(1) + ' s slower' : ' · same time');
  const done = ghostDone;
  ghostDone = null;
  if (done) done();
}

function stopGhosts() {
  if (ghostFrame) cancelAnimationFrame(ghostFrame);
  ghostFrame = null;
  ghostDone = null;
  byId('ghosts').innerHTML = '';
}

byId('fixTest').onclick = () => runGhosts();

// ---- Freeze the simulator with P ----
// The page publishes Pather/Freeze; in simulation the robot code pauses its clock while it is true.
// P is ignored while typing in a box, so the keyboard still works for the note field and the selectors.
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
// The simulator window only sees the keyboard while it has focus. While this page has focus, every key of
// the window's keyboard joystick (simgui-ds.json: A D W S stick, E R turn, Z X C V buttons, the number pad's
// hat and the rest) is sent to the robot as its GLFW key number, and the robot moves the simulated driver
// controller with them. The page sends a heartbeat while it has focus so the robot knows to keep them applied
// (a turn set with E/R is kept until the page loses focus). Typing in a text box is left alone.
function glfwKey(code) {
  let m;
  if ((m = /^Key([A-Z])$/.exec(code))) return m[1] === 'P' ? 0 : m[1].charCodeAt(0); // P is the freeze key
  if ((m = /^Digit([0-9])$/.exec(code))) return 48 + +m[1];
  if ((m = /^Numpad([0-9])$/.exec(code))) return 320 + +m[1];
  return {Comma: 44, Period: 46, Slash: 47, Space: 32, ArrowRight: 262, ArrowLeft: 263, ArrowDown: 264, ArrowUp: 265,
    Enter: 257, NumpadEnter: 257, Insert: 260, Delete: 261, PageUp: 266, PageDown: 267, Home: 268, End: 269}[code] || 0;
}
const held = new Set();
let sentKeys = null, keySeq = 0;
function sendKeys(force) {
  const text = [...held].sort((a, b) => a - b).join(',');
  // The number on the end makes every message different: the server drops a message that repeats the last
  // one, and the robot reads silence as "page not focused".
  if (text !== sentKeys || force) { if (sendString(5, text + '|' + (++keySeq))) sentKeys = text; }
}
// Only a text box swallows the keys. A dropdown that was just used keeps focus and would otherwise block them.
const typing = t => t && (/^(INPUT|TEXTAREA)$/.test(t.tagName) || t.isContentEditable);
for (const id of ['view', 'game']) byId(id).addEventListener('change', () => byId(id).blur());
document.addEventListener('keydown', e => {
  const k = glfwKey(e.code);
  if (!k || e.ctrlKey || e.metaKey || e.altKey || typing(e.target)) return;
  e.preventDefault(); // arrow keys and space would otherwise scroll the page
  held.add(k);
  sendKeys(false);
});
document.addEventListener('keyup', e => { if (held.delete(glfwKey(e.code))) sendKeys(false); });
addEventListener('blur', () => { held.clear(); sendKeys(false); });
document.addEventListener('visibilitychange', () => { if (document.hidden) { held.clear(); sendKeys(false); } });
setInterval(() => { if (document.hasFocus() && !document.hidden) sendKeys(true); }, 100);

// ---- Run simulator ----
// Freezes the planner's route, drives it, lists what is wrong with it (loops, barrier hits, a missed
// target, stretches that could be straight), and lets you paint over the parts you want better. Save
// improvements re-plans just those parts as the shortest line that keeps the robot clear of every
// obstacle, then drives the result next to the original. Each save is also sent to the robot's
// training/pather-corrections.jsonl like a correction.
const SIM_STEP = 0.05;
const SIM_RATE = 4; // simulated runs play this many times faster than real time
const SIM_CLEAR = 0.47;  // the planner's robot radius plus a little: how far re-planned lines stay from obstacles
const SIM_HIT = 0.40;    // closer than this to an obstacle counts as hitting it
const SIM_BRUSH = 0.45;  // how wide the highlighter is, metres

function densify(pts) {
  const out = [pts[0].slice()];
  for (let i = 1; i < pts.length; i++) {
    const [ax, ay] = pts[i - 1], [bx, by] = pts[i];
    const n = Math.max(1, Math.ceil(Math.hypot(bx - ax, by - ay) / SIM_STEP));
    for (let k = 1; k <= n; k++) out.push([ax + (bx - ax) * k / n, ay + (by - ay) * k / n]);
  }
  return out;
}

function simHitboxes() {
  return /^Crescendo/.test(shownGame || '') ? state.hitboxesCrescendo
    : /^Rebuilt/.test(shownGame || '') ? state.hitboxesRebuilt
    : /^Reefscape/.test(shownGame || '') ? state.hitboxesReefscape : [];
}

// Every obstacle as a convex polygon (counter-clockwise), grown by `margin` metres.
function obstaclePolys(margin) {
  const h = simHitboxes() || [], polys = [];
  for (let i = 0; i + 5 < h.length; i += 6) {
    const turn = h[i + 4] * Math.PI / 180, c = Math.cos(turn), s = Math.sin(turn);
    let local;
    if (h[i + 5] === 6) {
      const r = (h[i + 2] * Math.cos(Math.PI / 6) + margin) / Math.cos(Math.PI / 6);
      local = [0, 1, 2, 3, 4, 5].map(k => [r * Math.cos(k * Math.PI / 3), r * Math.sin(k * Math.PI / 3)]);
    } else {
      const w = h[i + 2] + margin, d = h[i + 3] + margin;
      local = [[-w, -d], [w, -d], [w, d], [-w, d]];
    }
    polys.push(local.map(([x, y]) => [h[i] + x * c - y * s, h[i + 1] + x * s + y * c]));
  }
  return polys;
}

function insidePoly(p, poly, eps) {
  for (let i = 0; i < poly.length; i++) {
    const [px, py] = poly[i], [qx, qy] = poly[(i + 1) % poly.length];
    if ((qx - px) * (p[1] - py) - (qy - py) * (p[0] - px) <= eps) return false;
  }
  return true;
}

// Does the segment a-b pass through the inside of the convex polygon (touching an edge is fine)?
function cutsPoly(a, b, poly) {
  let t0 = 0, t1 = 1;
  const dx = b[0] - a[0], dy = b[1] - a[1];
  for (let i = 0; i < poly.length; i++) {
    const [px, py] = poly[i], [qx, qy] = poly[(i + 1) % poly.length];
    const nx = -(qy - py), ny = qx - px;
    const num = nx * (a[0] - px) + ny * (a[1] - py), den = nx * dx + ny * dy;
    if (Math.abs(den) < 1e-12) { if (num <= 0) return false; continue; }
    const t = -num / den;
    if (den > 0) t0 = Math.max(t0, t); else t1 = Math.min(t1, t);
    if (t1 - t0 <= 0) return false;
  }
  return (t1 - t0) * Math.hypot(dx, dy) > 0.01;
}

function clear(a, b, polys) {
  const inField = p => p[0] >= 0 && p[0] <= FW && p[1] >= 0 && p[1] <= FH;
  if (!inField(a) || !inField(b)) return false;
  return !polys.some(poly => {
    // a line that starts inside an obstacle (a point picked beside it) may still leave it
    const skipA = insidePoly(a, poly, 1e-9), skipB = insidePoly(b, poly, 1e-9);
    return !(skipA || skipB) && cutsPoly(a, b, poly);
  });
}

// The shortest line from a to b that keeps clear of every obstacle: a visibility graph over the
// obstacle corners, searched with Dijkstra. Returns [a, ..., b], or a straight line if b can't be reached.
function shortestClear(a, b, polys) {
  const nodes = [a, b];
  for (const poly of polys) {
    for (const v of poly) {
      if (v[0] < 0 || v[0] > FW || v[1] < 0 || v[1] > FH) continue;
      if (polys.some(o => o !== poly && insidePoly(v, o, 1e-6))) continue;
      nodes.push(v);
    }
  }
  const n = nodes.length, dist = new Array(n).fill(Infinity), from = new Array(n).fill(-1), done = new Array(n).fill(false);
  dist[0] = 0;
  for (;;) {
    let u = -1;
    for (let i = 0; i < n; i++) if (!done[i] && dist[i] < Infinity && (u < 0 || dist[i] < dist[u])) u = i;
    if (u < 0 || u === 1) break;
    done[u] = true;
    for (let v = 0; v < n; v++) {
      if (done[v]) continue;
      const w = Math.hypot(nodes[u][0] - nodes[v][0], nodes[u][1] - nodes[v][1]);
      if (dist[u] + w < dist[v] && clear(nodes[u], nodes[v], polys)) { dist[v] = dist[u] + w; from[v] = u; }
    }
  }
  if (!done[0] || from[1] < 0) return [a, b];
  const out = [];
  for (let i = 1; i >= 0 && i !== -1; i = from[i]) { out.push(nodes[i]); if (i === 0) break; }
  return out.reverse();
}

function simplify(pts, eps) {
  if (pts.length < 3) return pts;
  const [ax, ay] = pts[0], [bx, by] = pts[pts.length - 1], len = Math.hypot(bx - ax, by - ay) || 1;
  let worst = 0, at = 0;
  for (let i = 1; i < pts.length - 1; i++) {
    const d = Math.abs((bx - ax) * (ay - pts[i][1]) - (ax - pts[i][0]) * (by - ay)) / len;
    if (d > worst) { worst = d; at = i; }
  }
  if (worst <= eps) return [pts[0], pts[pts.length - 1]];
  return simplify(pts.slice(0, at + 1), eps).slice(0, -1).concat(simplify(pts.slice(at), eps));
}

function segmentsCross(a, b, c, d) {
  const o = (p, q, r) => (q[0] - p[0]) * (r[1] - p[1]) - (q[1] - p[1]) * (r[0] - p[0]);
  const grow = (p, q) => { // a hair longer each way, so a crossing exactly at a corner still counts
    const l = Math.hypot(q[0] - p[0], q[1] - p[1]) || 1, e = 0.02;
    return [[p[0] - (q[0] - p[0]) / l * e, p[1] - (q[1] - p[1]) / l * e], [q[0] + (q[0] - p[0]) / l * e, q[1] + (q[1] - p[1]) / l * e]];
  };
  [a, b] = grow(a, b);
  [c, d] = grow(c, d);
  return o(a, b, c) * o(a, b, d) < 0 && o(c, d, a) * o(c, d, b) < 0;
}

// What is wrong with the line: [{kind, from, to}] over indices of the dense line.
function simAnalyze(dense, targets) {
  const issues = [], n = dense.length;
  const hit = obstaclePolys(SIM_HIT);
  let start = -1;
  for (let i = 0; i <= n; i++) {
    const bad = i < n && (hit.some(p => insidePoly(dense[i], p, 0)) ||
      dense[i][0] < 0 || dense[i][0] > FW || dense[i][1] < 0 || dense[i][1] > FH);
    if (bad && start < 0) start = i;
    if (!bad && start >= 0) { issues.push({kind: 'barrier', from: start, to: i - 1}); start = -1; }
  }
  const stride = 4; // 0.2 m pieces, to find where the line crosses itself
  const coarse = [];
  for (let i = 0; i < n; i += stride) coarse.push(i);
  if (coarse[coarse.length - 1] !== n - 1) coarse.push(n - 1);
  for (let i = 0; i + 1 < coarse.length; i++) {
    for (let j = i + 3; j + 1 < coarse.length; j++) {
      if (segmentsCross(dense[coarse[i]], dense[coarse[i + 1]], dense[coarse[j]], dense[coarse[j + 1]])) {
        issues.push({kind: 'loop', from: coarse[i], to: coarse[j + 1]});
        i = j; // one loop is one issue
        break;
      }
    }
  }
  const polys = obstaclePolys(SIM_CLEAR), window = 30;
  for (let i = 0; i + window < n; i += 10) {
    const a = dense[i], b = dense[i + window];
    let along = 0;
    for (let k = i + 1; k <= i + window; k++) along += Math.hypot(dense[k][0] - dense[k - 1][0], dense[k][1] - dense[k - 1][1]);
    const chord = Math.hypot(b[0] - a[0], b[1] - a[1]);
    if (along > chord * 1.03 + 0.03 && clear(a, b, polys)) {
      const last = issues[issues.length - 1];
      if (last?.kind === 'crooked' && i <= last.to) last.to = i + window;
      else issues.push({kind: 'crooked', from: i, to: i + window});
    }
  }
  targets.forEach((t, k) => {
    let best = 0, bestD = Infinity;
    dense.forEach((p, i) => { const d = Math.hypot(p[0] - t[0], p[1] - t[1]); if (d < bestD) { bestD = d; best = i; } });
    const last = k === targets.length - 1;
    if (bestD > (last ? 0.12 : 0.35)) issues.push({kind: 'miss', from: Math.max(0, best - 8), to: Math.min(n - 1, best + 8), by: bestD});
  });
  return issues;
}

const ISSUE_TEXT = {barrier: 'hits a barrier', loop: 'loops', crooked: 'not straight', miss: 'misses the target'};

function simDraw() {
  const line = pts => pts.map(p => p[0] + ',' + p[1]).join(' ');
  byId('simOrig').setAttribute('points', line(sim.original));
  if (!sim.driving?.started) byId('simLine').setAttribute('points', line(sim.dense));
  let marks = '';
  for (let i = 0; i < sim.dense.length; i++) {
    if (!sim.marks[i]) continue;
    let j = i;
    while (j + 1 < sim.dense.length && sim.marks[j + 1]) j++;
    marks += '<polyline points="' + line(sim.dense.slice(i, j + 1)) + '"/>';
    i = j;
  }
  byId('simMarks').innerHTML = marks;
  let dots = '';
  for (const issue of sim.showIssues ? sim.issues : []) { // only after Mark problems is pressed
    const p = sim.dense[Math.floor((issue.from + issue.to) / 2)];
    dots += '<circle cx="' + p[0] + '" cy="' + p[1] + '" r=".2" fill="none" stroke="' + (issue.kind === 'barrier' ? '#ff5252' : '#ffd400') +
      '" stroke-width=".06"/>';
  }
  byId('simIssues').innerHTML = dots;
  simDrawTargets();
  const marked = sim.marks.reduce((a, m) => a + m, 0);
  byId('simSave').disabled = marked === 0;
  byId('simBrush').classList.toggle('on', sim.tool === 'brush');
  byId('simErase').classList.toggle('on', sim.tool === 'erase');
}

// The numbered targets are the same size and shape as the regular picked targets (a robot-sized square). The
// field is drawn flipped or mirrored (and turned on a phone), so each number gets the opposite transform to
// stay upright and readable.
// Bezier handles, like PathPlanner: every waypoint has an "in" and an "out" control point. Defaults point along the
// way through the waypoint, a third of the way to the neighbour.
function simWaypoints() { return sim.anchors.map(a => a.p); }
function simDefaultHandles() {
  const all = simWaypoints();
  sim.handles = all.map((t, i) => {
    const prev = all[i - 1] || t, next = all[i + 1] || t;
    let dx = next[0] - prev[0], dy = next[1] - prev[1];
    const n = Math.hypot(dx, dy) || 1;
    dx /= n; dy /= n;
    const back = all[i - 1] ? Math.hypot(t[0] - prev[0], t[1] - prev[1]) / 3 : 0;
    const fwd = all[i + 1] ? Math.hypot(next[0] - t[0], next[1] - t[1]) / 3 : 0;
    return {in: [t[0] - dx * back, t[1] - dy * back], out: [t[0] + dx * fwd, t[1] + dy * fwd]};
  });
}
// One leg of the path, exactly the cubic bezier PathPlanner (and so the robot) drives between two waypoints.
function simLeg(i, steps) {
  const all = simWaypoints(), p0 = all[i], p1 = sim.handles[i].out, p2 = sim.handles[i + 1].in, p3 = all[i + 1], out = [];
  for (let k = 0; k <= steps; k++) {
    const t = k / steps, u = 1 - t;
    out.push([0, 1].map(c => u * u * u * p0[c] + 3 * u * u * t * p1[c] + 3 * u * t * t * p2[c] + t * t * t * p3[c]));
  }
  return out;
}
function simCurvePoints() {
  const out = [simWaypoints()[0].slice()];
  for (let i = 0; i + 1 < sim.anchors.length; i++) out.push(...simLeg(i, 24).slice(1));
  return out;
}
// The first leg (from..to) whose curve runs into something or off the field, or -1.
function simBadLeg(from, to) {
  const polys = obstaclePolys(SIM_HIT);
  for (let i = Math.max(0, from); i <= Math.min(sim.anchors.length - 2, to); i++) {
    if (simLeg(i, 24).some(p => p[0] < 0 || p[0] > FW || p[1] < 0 || p[1] > FH || polys.some(poly => insidePoly(p, poly, 0)))) return i;
  }
  return -1;
}
// Start with the targets only (a smooth curve through them), then add a waypoint wherever a leg would hit
// something, taken from the robot's own clear route, until every leg is clear.
function simFit(guide) {
  sim.anchors = sim.points.map(p => ({p: p.slice(), via: false, g: 0}));
  let from = 0;
  sim.anchors.forEach((a, i) => {
    let best = from, bestD = Infinity;
    for (let k = from; k < guide.length; k++) { const d = Math.hypot(guide[k][0] - a.p[0], guide[k][1] - a.p[1]); if (d < bestD) { bestD = d; best = k; } }
    a.g = from = i === 0 ? 0 : best;
  });
  for (let n = 0; n < 120; n++) {
    simDefaultHandles();
    const bad = simBadLeg(0, 1e9);
    if (bad < 0) { // like the robot: a long leg gets a waypoint on the clear route so it can't wander off it
      let longest = -1, len = 2.0;
      for (let i = 0; i + 1 < sim.anchors.length; i++) {
        const A = sim.anchors[i], B = sim.anchors[i + 1], d = Math.hypot(A.p[0] - B.p[0], A.p[1] - B.p[1]);
        if (B.g - A.g >= 2 && d > len) { len = d; longest = i; }
      }
      if (longest < 0) return;
      const mid = (sim.anchors[longest].g + sim.anchors[longest + 1].g) >> 1;
      sim.anchors.splice(longest + 1, 0, {p: [guide[mid][0], guide[mid][1]], via: true, g: mid});
      continue;
    }
    const ia = sim.anchors[bad].g, ib = sim.anchors[bad + 1].g;
    if (ib - ia < 2) return;
    const mid = (ia + ib) >> 1;
    sim.anchors.splice(bad + 1, 0, {p: [guide[mid][0], guide[mid][1]], via: true, g: mid});
  }
}
function simDragHandle(event) {
  const d = sim.drag, h = sim.handles[d.i], a = simWaypoints()[d.i];
  const [x, y] = fieldPoint(event);
  const mine = d.kind, other = mine === 'in' ? 'out' : 'in';
  const keep = {in: h.in.slice(), out: h.out.slice()};
  h[mine] = [x, y];
  // The other side keeps its length and swings to stay in line (a smooth corner), like a linked PathPlanner waypoint.
  const len = Math.hypot(h[other][0] - a[0], h[other][1] - a[1]);
  const dx = a[0] - x, dy = a[1] - y, n = Math.hypot(dx, dy) || 1;
  if (len > 0.01) h[other] = [a[0] + dx / n * len, a[1] + dy / n * len];
  if (simBadLeg(d.i - 1, d.i) >= 0) { // a curve may not run into anything: the handle stays where it was
    h.in = keep.in; h.out = keep.out;
    byId('simInfo').textContent = 'That curve would hit something, so the handle stays put.';
    return;
  }
  sim.edited = true;
  sim.current = simCurvePoints();
  sim.dense = densify(sim.current);
  sim.marks = new Uint8Array(sim.dense.length);
  sim.issues = [];
  simDraw();
}
function simDrawTargets() {
  if (!sim?.anchors) { if (sim) byId('simTargets').innerHTML = ''; return; }
  const m = byId('world').transform.baseVal.consolidate()?.matrix;
  const det = m ? m.a * m.d - m.b * m.c : 1;
  const upright = m ? 'matrix(' + [m.d / det, -m.b / det, -m.c / det, m.a / det, 0, 0].join(' ') + ')' : '';
  // Waypoints drawn like PathPlanner's: a square anchor with a control handle (a small dot on a line) on each
  // side, along the way the path goes through it. The start is green and has only the outgoing handle, the end
  // is red and has only the incoming one, the rest are white. The number sits in the square, upright in every view.
  const all = simWaypoints();
  const waypoint = (t, i) => {
    const h = sim.handles?.[i];
    const first = i === 0, end = i === all.length - 1;
    const color = first ? '#4caf50' : end ? '#f44336' : '#ffffff';
    const via = sim.anchors[i].via;
    const label = via || i === 0 ? '' : sim.anchors.slice(0, i + 1).filter(q => !q.via).length - 1;
    const handle = (kind, q) => '<line x1="0" y1="0" x2="' + (q[0] - t[0]) + '" y2="' + (q[1] - t[1]) + '" stroke="#bbb" stroke-width=".05"/>' +
      '<circle data-h="' + i + ':' + kind + '" cx="' + (q[0] - t[0]) + '" cy="' + (q[1] - t[1]) + '" r=".16" fill="#ffffff" stroke="#111" stroke-width=".04" style="cursor:grab;pointer-events:all"/>';
    // The square is the same 0.85 m size as the regular targets and stays square to the field; only the handles turn.
    return '<g transform="translate(' + t[0] + ' ' + t[1] + ')">' +
      (h && !first ? handle('in', h.in) : '') + (h && !end ? handle('out', h.out) : '') +
      (via ? '<rect x="-.18" y="-.18" width=".36" height=".36" rx=".05" fill="#9fb3c8" stroke="#111" stroke-width=".04"/>' :
        '<rect x="-.425" y="-.425" width=".85" height=".85" rx=".08" fill="' + color + '" fill-opacity=".85" stroke="#111" stroke-width=".05"/>') +
      '<text transform="' + upright + '" y=".11" font-size=".34" text-anchor="middle" fill="#111" stroke="none" style="font-weight:700">' + label + '</text>' +
      '</g>';
  };
  byId('simTargets').innerHTML = all.map(waypoint).join('');
}

function simCheck() {
  sim.issues = simAnalyze(sim.dense, sim.targets);
  const counts = {};
  for (const i of sim.issues) counts[i.kind] = (counts[i.kind] || 0) + 1;
  const found = Object.entries(counts).map(([k, v]) => (v > 1 ? v + '× ' : '') + ISSUE_TEXT[k]).join(' · ');
  // Nothing is pointed out unless asked: the analysis only shows after Mark problems is pressed.
  byId('simInfo').dataset.problems = sim.showIssues ? (sim.issues.length ? 'Problems: ' + found + ' (red/yellow rings)' : 'No problems found') : '';
  byId('simInfo').textContent = byId('simInfo').dataset.problems;
}

// Run simulator makes up its own trips: a random start and goal that are clear of the obstacles, planned
// by the robot's own route planner (the one that drives the real bot) so there is something to critique.
let simAsk = 0;

// A trip: a start and 2 to 4 targets, each leg crossing the field (to the other half, at least 6 m away).
function simScenario() {
  const polys = obstaclePolys(SIM_CLEAR), free = p => !polys.some(q => insidePoly(p, q, 0));
  const count = 2 + Math.floor(Math.random() * 3);
  const spot = right => [(right ? FW / 2 + 1 : 0.7) + Math.random() * (FW / 2 - 1.7), 0.7 + Math.random() * (FH - 1.4)];
  for (let tries = 0; tries < 500; tries++) {
    let right = Math.random() < 0.5;
    const pts = [];
    for (let k = 0; k <= count; k++, right = !right) {
      let p;
      for (let t = 0; t < 30 && !(p && free(p)); t++) p = spot(right);
      if (!free(p)) break;
      pts.push(p);
    }
    if (pts.length === count + 1) return pts;
  }
  return [[1.5, 1], [FW - 1.5, FH - 1]];
}

function chainClear(points) { // the page's own planner: shortest clear line through the points in order
  const polys = obstaclePolys(SIM_CLEAR), out = [points[0]];
  for (let i = 1; i < points.length; i++) out.push(...shortestClear(points[i - 1], points[i], polys).slice(1));
  return out;
}

// Trips are planned by the robot ahead of time (one at a time, up to SIM_STOCK waiting) so that Run
// simulator and New path show one at once. With none ready they wait for the robot's.
const SIM_STOCK = 8;
const simStock = [];
let simFlight = null; // the trip the robot is planning now: {id, points, game, at}

function simPrefetch() {
  if (!connected() || !simHitboxes()?.length) return;
  if (simFlight && performance.now() - simFlight.at > 3000) simFlight = null; // the robot never answered
  if (simFlight || simStock.length >= SIM_STOCK) return;
  const points = simScenario(), id = ++simAsk;
  if (sendDoubles(6, [id, ...points.flat()])) simFlight = {id, points, game: shownGame, at: performance.now()};
}

setInterval(() => {
  const r = state.simRoute;
  if (simFlight && r?.length >= 1 && r[0] === simFlight.id) {
    const route = [];
    for (let i = 1; i + 2 < r.length; i += 3) route.push([r[i], r[i + 1]]);
    if (route.length >= 2) simStock.push({points: simFlight.points, route, game: simFlight.game});
    simFlight = null;
  }
  if (sim && simWaiting && simStock.length) simGenerate();
  simPrefetch();
}, 50);

let simWaiting = false; // Run simulator / New path asked while none was ready: load the next one the robot sends
function simGenerate() {
  while (simStock.length && simStock[0].game !== shownGame) simStock.shift(); // planned for another field
  if (simStock.length) {
    const t = simStock.shift();
    simWaiting = false;
    simLoad(t.route, t.points, '');
  } else { // only the robot's own planner makes routes here, so wait for it
    simWaiting = true;
    byId('simInfo').textContent = 'Planning a trip with the robot…';
  }
  simPrefetch();
}

function simLoad(planned, points, note) {
  sim.points = points;
  simFit(planned); // the path is bezier curves: what you see is what the robot drives
  const curve = simCurvePoints(), dense = densify(curve);
  Object.assign(sim, {original: curve, current: curve.map(p => p.slice()), dense, marks: new Uint8Array(dense.length), points,
    targets: points.slice(1).map(p => p.slice()), edited: false, drag: null, pose: [points[0][0], points[0][1], 0], waiting: null, saves: 0, showIssues: false});
  simCheck();
  byId('simInfo').dataset.problems += note;
  simDraw();
  simDrive();
}

// Run: the real robot code drives the trip in the simulator, at the real speeds and with the real physics.
// The robot is put at the start and drives its normal "drive to point" trip through the numbered targets;
// the page draws where it really went, and that driven path is what you highlight.
function simDrive() {
  if (!sim?.points) return;
  stopGhosts();
  if (!connected() || !state.enabled) {
    byId('simInfo').textContent = 'Enable teleop first (Return key on this page, or the Driver Station), then press Run.';
    return;
  }
  const id = ++simAsk;
  const ok = sendDoubles(8, [id, ...simWaypoints().flatMap((t, i) => [...t, ...sim.handles[i].in, ...sim.handles[i].out])]);
  if (!ok) return;
  sim.driving = {id, driven: [], started: false, at: performance.now(), startedAt: 0};
  byId('simInfo').textContent = 'Driving the real robot…';
  simDraw();
}

function simDriveStep() {
  const d = sim?.driving;
  if (!d) return;
  const now = performance.now();
  if (state.active) {
    if (!d.started) { d.started = true; d.startedAt = now; byId('simLine').setAttribute('points', ''); }
    const p = state.pose;
    const last = d.driven[d.driven.length - 1];
    if (p && (!last || Math.hypot(p[0] - last[0], p[1] - last[1]) > 0.03)) {
      d.driven.push([p[0], p[1]]);
      byId('simLine').setAttribute('points', d.driven.map(q => q[0] + ',' + q[1]).join(' '));
      byId('simInfo').textContent = 'Driving the real robot… ' + ((now - d.startedAt) / 1000).toFixed(1) + ' s';
    }
  } else if (d.started || now - d.at > 4000) { // finished, or it never started
    sim.driving = null;
    if (d.driven.length < 2) {
      byId('simInfo').textContent = 'The robot did not start the trip. Restart the simulator so it has the new code, enable teleop, then press Run. Your path is kept.';
      simDraw();
      return;
    }
    const secs = (now - d.startedAt) / 1000;
    let meters = 0;
    for (let i = 1; i < d.driven.length; i++) meters += Math.hypot(d.driven[i][0] - d.driven[i - 1][0], d.driven[i][1] - d.driven[i - 1][1]);
    // Anything you highlighted while it was driving carries over onto the path it really drove.
    const painted = sim.dense.filter((p, i) => sim.marks[i]);
    sim.current = d.driven.map(p => p.slice());
    sim.dense = densify(sim.current);
    sim.marks = new Uint8Array(sim.dense.length);
    for (let i = 0; i < sim.dense.length; i++) {
      if (painted.some(q => Math.hypot(q[0] - sim.dense[i][0], q[1] - sim.dense[i][1]) <= SIM_BRUSH)) sim.marks[i] = 1;
    }
    simCheck();
    byId('simInfo').dataset.problems = 'Real robot: ' + secs.toFixed(1) + ' s (' + meters.toFixed(1) + ' m)' + (sim.showIssues ? ' · ' + byId('simInfo').dataset.problems : '');
    byId('simInfo').textContent = byId('simInfo').dataset.problems;
    simDraw();
  }
}
setInterval(simDriveStep, 40);

function simOpen() {
  if (!connected()) return alert('Run simulator needs the robot connection (the page says ' + byId('connection').textContent + ').');
  sim = {original: [], current: [], dense: [], marks: new Uint8Array(0), targets: [], tool: 'brush', painting: false,
    issues: [], waiting: null, pose: null, game: byId('game').value || state.field, red: !!state.red, saves: 0};
  byId('sim').setAttribute('visibility', 'visible');
  byId('simBar').hidden = false;
  byId('field').classList.add('simming');
  byId('simHelp').textContent = 'Drag over any part of the route you don\'t like (Shift or Erase removes), then Save improvements.';
  simDraw();
  simGenerate();
}

function simClose() {
  stopGhosts();
  sim = null;
  byId('sim').setAttribute('visibility', 'hidden');
  byId('simBar').hidden = true;
  byId('field').classList.remove('simming');
  dirty = true;
}

function simPaint(event) {
  const [x, y] = fieldPoint(event);
  const on = sim.tool === 'brush' && !event.shiftKey ? 1 : 0;
  for (let i = 0; i < sim.dense.length; i++) {
    if (Math.hypot(sim.dense[i][0] - x, sim.dense[i][1] - y) <= SIM_BRUSH) sim.marks[i] = on;
  }
  simDraw();
}

function simImprove() {
  const d = sim.dense, n = d.length, polys = obstaclePolys(SIM_CLEAR), out = [], runs = [];
  for (let i = 0; i < n;) {
    if (!sim.marks[i]) { out.push(d[i]); i++; continue; }
    let j = i;
    while (j + 1 < n && sim.marks[j + 1]) j++;
    const a = i > 0 ? d[i - 1] : d[0];
    let b = j + 1 < n ? d[j + 1] : d[n - 1];
    if (j === n - 1) { // the route's end belongs on its target
      const t = sim.targets.find(q => Math.hypot(q[0] - b[0], q[1] - b[1]) < 1.5);
      if (t) b = t.slice();
    }
    runs.push({from: d[i].slice(), to: d[j].slice()});
    const via = []; // targets this stretch passes through must still be visited, in order
    for (const t of sim.targets) {
      let best = -1, bestD = 0.5;
      for (let k = i; k <= j; k++) { const dd = Math.hypot(d[k][0] - t[0], d[k][1] - t[1]); if (dd < bestD) { bestD = dd; best = k; } }
      if (best >= 0) via.push({k: best, t});
    }
    via.sort((p, q) => p.k - q.k);
    const chain = [a.slice(), ...via.map(v => v.t.slice()), b.slice()];
    const fixed = [chain[0]];
    for (let c = 1; c < chain.length; c++) fixed.push(...shortestClear(chain[c - 1], chain[c], polys).slice(1));
    if (i === 0) out.push(a.slice());
    for (const p of fixed.slice(1, j === n - 1 ? undefined : -1)) out.push(p);
    i = j + 1;
  }
  const before = sim.current;
  sim.current = simplify(out, 0.02);
  sim.dense = densify(sim.current);
  sim.marks = new Uint8Array(sim.dense.length);
  sim.saves++;
  simCheck();
  simDraw();
  const r = v => Math.round(v * 100) / 100, rr = p => p.map(r);
  const report = {version: 2, kind: 'simulator-improve', time: new Date().toISOString(), game: sim.game, redAlliance: sim.red,
    robot: sim.pose?.map(r), targets: sim.targets.map(rr), planned: sim.original.map(rr), before: before.map(rr),
    marked: runs.map(q => ({from: rr(q.from), to: rr(q.to)})), improved: sim.current.map(rr),
    problemsAfter: sim.issues.map(i => i.kind)};
  const kept = JSON.parse(localStorage.getItem('patherCorrections') || '[]');
  kept.push(report);
  localStorage.setItem('patherCorrections', JSON.stringify(kept));
  const sent = sendString(3, JSON.stringify(report));
  const problems = byId('simInfo').dataset.problems;
  runGhosts(() => {
    byId('simInfo').textContent = byId('simInfo').textContent + ' · ' + problems + (sent ? ' · saved on the robot' : ' · saved in this browser only');
  }, [{pts: sim.current, color: '#ffffff', name: 'Improved'}, {pts: sim.original, color: '#ff8a5c', name: 'Original'}], 'simInfo', SIM_RATE);
}

// Run simulator: hundreds of real trips, driven by the robot code in waves, criticised as they finish.
let batchOpen = false;
// Every generated path as soon as its trip finishes; the newest few also show their bezier curves.
function pathsSvg() {
  let list = [];
  try { list = state.paths ? JSON.parse(state.paths) : []; } catch (e) { list = []; }
  let svg = '';
  list.forEach((t, i) => {
    const fresh = i >= list.length - 20;
    svg += '<polyline points="' + t.d.map(p => p[0] + ',' + p[1]).join(' ') + '" stroke="#ffffff" stroke-opacity="' + (fresh ? .8 : .22) + '" stroke-width="' + (fresh ? .07 : .04) + '"/>';
    for (let k = 0; fresh && k + 1 < t.c.length; k++) {
      const p = t.c[k], q = t.c[k + 1];
      svg += '<path d="M' + p[0] + ' ' + p[1] + ' C' + p[4] + ' ' + p[5] + ' ' + q[2] + ' ' + q[3] + ' ' + q[0] + ' ' + q[1] + '" stroke="#ffd400" stroke-width=".05" stroke-dasharray=".16 .1" fill="none"/>';
    }
  });
  byId('batchInfo').textContent = (list.length ? list.length + ' paths shown' : 'Generating paths…') + ' · each white line is a trip as the robot drove it, yellow dashes are its bezier curves';
  return svg;
}
function batchDraw() {
  let parsed = null;
  try { parsed = state.batch ? JSON.parse(state.batch) : null; } catch (e) { parsed = null; }
  byId('batchStart').disabled = !!parsed?.running;
  byId('batchStop').disabled = !parsed?.running;
  byId('batch').innerHTML = pathsSvg();
  const s = parsed?.summary;
  if (!parsed) byId('batchInfo').textContent = 'Waiting for the robot (is the simulator running?)';
  else if (!state.paths && !parsed.running) byId('batchInfo').textContent = 'Press Start.';
  if (!s) { byId('batchTable').innerHTML = ''; return; }
  const probs = Object.entries(s.problems).sort((a, b) => b[1] - a[1]).map(([k, v]) => k + ' ' + v).join(' · ');
  const best = s.variants.slice(0, 3).map(v => 'handle ' + v.handle + ' / leg ' + v.maxLeg + ' m: score ' + v.avgScore + ' (' + v.arrivedPct + '% arrived)').join('<br>');
  byId('batchTable').innerHTML = '<b>' + s.trips + ' trips judged · robots together: closest ' + s.robots.closest + ' m, ' + s.robots.collisions + ' collisions</b><br><b>Criticism:</b> ' +
    (probs || 'none') + '<br><b>Best curve settings so far:</b><br>' + best;
}
setInterval(() => { if (batchOpen) batchDraw(); }, 500);

byId('simStart').onclick = () => {
  if (!connected()) return alert('Run simulator needs the robot connection (the page says ' + byId('connection').textContent + ').');
  batchOpen = true;
  byId('batchBar').hidden = false;
  byId('batch').setAttribute('visibility', 'visible');
  byId('field').classList.add('batching');
  batchDraw();
};
byId('batchStart').onclick = () => { sendString(9, 'start ' + Date.now()); byId('batchInfo').textContent = 'Starting…'; };
byId('batchStop').onclick = () => sendString(9, 'stop ' + Date.now());
byId('batchClose').onclick = () => {
  batchOpen = false;
  byId('batchBar').hidden = true;
  byId('batch').setAttribute('visibility', 'hidden');
  byId('field').classList.remove('batching');
};
byId('simClose').onclick = simClose;
byId('simNew').onclick = () => { stopGhosts(); if (sim) sim.driving = null; simGenerate(); };
byId('simRun').onclick = () => simDrive();
byId('simBrush').onclick = () => { sim.tool = 'brush'; simDraw(); };
byId('simErase').onclick = () => { sim.tool = 'erase'; simDraw(); };
byId('simClear').onclick = () => { sim.marks.fill(0); simDraw(); };
byId('simSuggest').onclick = () => {
  sim.showIssues = true;
  simCheck();
  for (const issue of sim.issues) {
    for (let i = Math.max(0, issue.from - 4); i <= Math.min(sim.dense.length - 1, issue.to + 4); i++) sim.marks[i] = 1;
  }
  simDraw();
};
byId('simSave').onclick = simImprove;
byId('field').addEventListener('pointerdown', event => {
  if (!sim) return;
  const tag = event.target.dataset?.h;
  if (tag) {
    const [i, kind] = tag.split(':');
    sim.drag = {i: +i, kind};
    byId('field').setPointerCapture(event.pointerId);
    event.preventDefault();
    return;
  }
  sim.painting = true;
  byId('field').setPointerCapture(event.pointerId);
  simPaint(event);
});
byId('field').addEventListener('pointermove', event => { if (sim?.drag) simDragHandle(event); else if (sim?.painting) simPaint(event); });
byId('field').addEventListener('pointerup', () => { if (sim) { sim.painting = false; sim.drag = null; } });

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

// Operator screen: asks the robot for its state and its newest picture, again and again.
// It only reads. Times come from the robot's configuration; these are used until the first answer.
'use strict';

let pollMs = 200;
let linkTimeoutMs = 2000;
const PICTURE_PAUSE_MS = 30;    // between two requests for a picture
const PICTURE_RETRY_MS = 500;   // after a failed request
const SOUND_REPEAT_MS = 2000;

const byId = (id) => document.getElementById(id);
const pause = (ms) => new Promise((done) => setTimeout(done, ms));
const metres = (value) => `${value.toFixed(1)} m`;

let lastAnswer = -Infinity;     // when the robot last answered
let videoLive = false;
let connected = false;
// Keys of the hazards the operator confirmed with OK; they no longer beep.
const acknowledged = new Set();

// ---- Banner ----------------------------------------------------------------------------------

// The banner for a state: [colour name, title, text].
function bannerFor(state) {
  const nearest = state.nearest_m === null ? '' : `Nearest hazard ${metres(state.nearest_m)} away.`;
  switch (state.safety) {
    case 'estop':
      return ['estop', 'E-STOP', `All motion stopped. ${state.estop_hint}`];
    case 'blocked':
      return ['blocked', 'BLOCKED', state.nearest_m === null ?
        'Hazard in the way. Turn or walk away.' :
        `Hazard ${metres(state.nearest_m)} away. Turn or walk away.`];
    case 'no_data':
      return ['no_data', 'NO HAZARD DATA', 'Walking is blocked until hazard detection is back.'];
    case 'clear':
      return state.hazard_protection ?
        ['clear', 'CLEAR', nearest || 'Walking allowed.'] :
        ['off', 'HAZARD PROTECTION OFF', 'The robot can walk onto hazards.'];
    default:
      return ['lost', 'LINK LOST', 'No answer from the robot\'s safety system.'];
  }
}

function showBanner([kind, title, text]) {
  // Only touch the page when something changed, so screen readers don't repeat themselves.
  if (document.body.dataset.banner !== kind) document.body.dataset.banner = kind;
  if (byId('banner-title').textContent !== title) byId('banner-title').textContent = title;
  if (byId('banner-text').textContent !== text) byId('banner-text').textContent = text;
}

// ---- Alerts ----------------------------------------------------------------------------------

const rows = new Map();         // hazard key -> list item

// A new line in the alert list, with its OK button.
function makeRow(hazard) {
  const row = document.createElement('li');
  const name = document.createElement('span');
  const place = document.createElement('span');
  const button = document.createElement('button');
  name.className = 'name';
  place.className = 'place';
  name.textContent = `#${hazard.id} ${hazard.name}`;
  button.type = 'button';
  button.textContent = 'OK';
  button.setAttribute('aria-label', `Acknowledge hazard ${hazard.id}`);
  button.addEventListener('click', () => {
    acknowledged.add(hazard.key);
    row.classList.remove('new');
    button.remove();
  });
  row.append(name, place, button);
  row.classList.add('new');
  return row;
}

// Bring the list on the page in line with the robot's hazard list.
function showAlerts(hazards) {
  const list = byId('alert-list');
  const keys = new Set(hazards.map((hazard) => hazard.key));
  for (const [key, row] of rows) {
    if (!keys.has(key)) {       // the robot was restarted
      row.remove();
      rows.delete(key);
      acknowledged.delete(key);
    }
  }
  // Newest first: go from the oldest to the newest and put each new one on top.
  for (const hazard of [...hazards].reverse()) {
    if (!rows.has(hazard.key)) {
      rows.set(hazard.key, makeRow(hazard));
      list.prepend(rows.get(hazard.key));
      list.scrollTop = 0;
      beep();
    }
    rows.get(hazard.key).querySelector('.place').textContent = hazard.distance_m === null ?
      'position unknown' : `${metres(hazard.distance_m)}, ${hazard.direction}`;
  }
  byId('no-alerts').hidden = hazards.length > 0;
}

// ---- Sound: browsers only allow it after a tap -------------------------------------------------

let audio = null;

// Two short tones; silent until sound is turned on.
function beep() {
  if (!audio || audio.state !== 'running') return;
  for (const start of [0, 0.22]) {
    const tone = audio.createOscillator();
    const volume = audio.createGain();
    tone.frequency.value = 880;
    volume.gain.setValueAtTime(0.4, audio.currentTime + start);
    volume.gain.exponentialRampToValueAtTime(0.001, audio.currentTime + start + 0.18);
    tone.connect(volume).connect(audio.destination);
    tone.start(audio.currentTime + start);
    tone.stop(audio.currentTime + start + 0.2);
  }
}

function showSound() {
  const on = audio !== null && audio.state === 'running';
  byId('sound').textContent = on ? 'Sound on' : 'Turn sound on';
  byId('sound').setAttribute('aria-pressed', String(on));
}

byId('sound').addEventListener('click', async () => {
  if (!audio) {
    audio = new AudioContext();
    audio.addEventListener('statechange', showSound);
    await audio.resume();
    beep();
  } else if (audio.state === 'running') {
    await audio.suspend();
  } else {
    await audio.resume();
    beep();
  }
  showSound();
});

// Keep beeping until every hazard is confirmed.
setInterval(() => {
  if (connected && [...rows.keys()].some((key) => !acknowledged.has(key))) beep();
}, SOUND_REPEAT_MS);

// ---- State -----------------------------------------------------------------------------------

// GET from the robot; throws on an error or when the answer takes too long.
async function ask(target) {
  const answer = await fetch(target, {cache: 'no-store', signal: AbortSignal.timeout(linkTimeoutMs)});
  if (!answer.ok) throw new Error(`${target}: ${answer.status}`);
  return answer;
}

// Put a fresh answer on the screen.
function show(state) {
  connected = true;
  pollMs = state.poll_period_s * 1000;
  linkTimeoutMs = state.link_timeout_s * 1000;
  videoLive = state.video_live;
  byId('alerts').hidden = false;
  showBanner(bannerFor(state));
  showAlerts(state.hazards);
  byId('drive').textContent = `Drive button: ${state.driving ? 'HELD' : 'released'}`;
  byId('drive').classList.toggle('held', state.driving);
  byId('link').textContent = 'Connected';
}

function showLost() {
  // Hide everything that may no longer be true.
  connected = false;
  videoLive = false;
  showBanner(['lost', 'LINK LOST', 'No contact with the robot. Reconnecting...']);
  byId('alerts').hidden = true;
  byId('drive').textContent = 'Drive button: unknown';
  byId('drive').classList.remove('held');
  byId('link').textContent = 'Not connected';
}

async function stateLoop() {
  for (;;) {
    try {
      const state = await (await ask('state')).json();
      lastAnswer = performance.now();
      show(state);
    } catch (error) {
      // Not reachable: the check below shows LINK LOST after the time limit.
    }
    await pause(pollMs);
  }
}

// Runs on its own, so it also works while a request hangs.
setInterval(() => {
  if (performance.now() - lastAnswer > linkTimeoutMs) showLost();
  byId('no-video').hidden = videoLive;
}, 200);

// ---- Video -----------------------------------------------------------------------------------

// Show the newest picture, then ask for the next. The robot sends no picture twice.
async function pictureLoop() {
  const picture = byId('picture');
  let shown = '';
  for (;;) {
    let wait = PICTURE_PAUSE_MS;
    try {
      const answer = await ask(`frame.jpg?shown=${shown}`);
      if (answer.status === 200) {
        const url = URL.createObjectURL(await answer.blob());
        const old = picture.src;
        picture.src = url;
        await picture.decode();
        picture.hidden = false;
        if (old) URL.revokeObjectURL(old);
        shown = answer.headers.get('Frame-Number');
      }
    } catch (error) {
      wait = PICTURE_RETRY_MS;
    }
    await pause(wait);
  }
}

stateLoop();
pictureLoop();

// Page controller: connection (WebUSB, demo, or the dev bridge), tabs,
// presentation mode, theme, and the wiring between a DiagnosticSession and the views.

import { Crazyradio, CRADIO_VID, CRADIO_PID } from './crazyradio.js';
import { scan, scanPlan } from './scanner.js';
import { DiagnosticSession } from './session.js';
import { SimFirmware, FakeCrazyradioDevice, SCENARIOS, ROOM, roomDevice } from './sim.js';
import { FleetSession, isUp, memberStatus } from './fleet.js';
import { as2Config, fromPrefs, rename, selectedOf, setSelected, uriKey } from './fleetstore.js';
import { parseRadioUri } from './crtp.js';
import { THRESHOLDS } from './diagnostics.js';
import { SETUPS, DEFAULT_SETUP, setupById } from './setups.js';
import { FLIGHT, FlightState } from './flight.js';
import { As2Link, AS2_DEFAULT_URL } from './as2link.js';
import { SimAs2Link } from './simhelper.js';
import { $, el } from './ui/dom.js';
import { Overview } from './ui/overview.js';
import { ReviewView } from './ui/review-view.js';
import { SwarmView } from './ui/swarm-view.js';
import { FleetView } from './ui/fleet-view.js';
import { ScanView } from './ui/scan-view.js';
import { SWARM, SwarmColors, dronePose, isAirborne, separation, swarmMode } from './swarm.js';
import { PageFlightRecorder } from './flightlog.js';
import { Preflight } from './ui/preflight.js';
import { TuningView } from './ui/tuning-view.js';
import { ParamsView } from './ui/params-view.js';
import { ConsoleView } from './ui/console-view.js';

const PREFS_KEY = 'flightdeck.prefs.v1';
const THEME_KEY = 'flightdeck.theme';
const TABS = ['overview', 'review', 'preflight', 'tuning', 'params', 'console', 'help'];
const STEPS = ['radio', 'link', 'platform', 'toc', 'params', 'telemetry'];
const q = new URLSearchParams(location.search);

let session = null;
let mode = null; // 'radio' | 'demo' | 'bridge'
/** The simulated drone while in demo mode: it can fly the demo route. */
let demoFirmware = null;
/** How the last connection was made, so a stalled link can be reconnected the same way. */
let lastConnect = null;
let recovering = false;
let setup = SETUPS[DEFAULT_SETUP];
let userCancelled = false;
/** Multi mode: several drones live at once on one Crazyradio (fleet.js, radioshare.js). */
let multi = false;
/** The drones Multi mode remembers: [{uri, name, selected}] (fleetstore.js), kept in the preferences. */
let fleetList = [];
/** The fleet being watched (Multi mode, connected), else null. */
let fleet = null;
/** The fleet drone the 3D view follows (null: the first live one). */
let fleetFocus = null;

// ------------------------------------------------------------------ messages

let toastTimer = null;
function notice(text) {
  let t = document.querySelector('.toast');
  if (!t) {
    t = el('div', { class: 'toast', role: 'status' });
    document.body.append(t);
  }
  t.textContent = text;
  t.hidden = false;
  clearTimeout(toastTimer);
  toastTimer = setTimeout(() => { t.hidden = true; }, 6000);
}

function showError(text) {
  const e = $('error');
  e.hidden = !text;
  e.textContent = text ?? '';
  if (text) e.scrollIntoView({ block: 'nearest' });
}

// ------------------------------------------------------------------ views

function badge(id, text, cls = '') {
  const b = $(id);
  b.hidden = !text;
  b.textContent = text ?? '';
  b.className = `tab-badge ${cls}`;
}

const overview = new Overview();
// The Review tab: hidden until a flight has landed, then one flight at a time.
const reviewView = new ReviewView((id) => as2?.getFlight(id));

/** A recorded flight (the page's own, or one the Aerostack2 helper recorded): unlock Review. */
function onFlightRecorded(log) {
  let id;
  try {
    id = reviewView.add(log, { select: true });
  } catch (e) {
    console.error('Flight log not shown', e);
    return;
  }
  const tab = $('t-review');
  const first = tab.hidden;
  tab.hidden = false;
  tab.classList.remove('unlocked');
  void tab.offsetWidth;
  tab.classList.add('unlocked');
  if ($('tab-review').hidden) badge('badge-review', 'NEW', 'new');
  if (first) as2?.listFlights(); // earlier flights, to compare
  const f = reviewView.flights.get(id);
  notice(`Flight review ready: ${Math.round(f.a.airborneS)} s in the air, ${f.a.distance.toFixed(1)} m flown. Open the Review tab.`);
}
const preflight = new Preflight({
  // Demo: the simulated student does what the Flow deck test asks (flow_test.py's steps).
  onFlowStep: (step) => {
    if (mode !== 'demo' || !demoFirmware) return;
    const [x, y] = demoFirmware._hand();
    if (step === 1) demoFirmware.moveHand([x, y, 0.35], 1.2);
    else if (step === 2) demoFirmware.moveHand([x + 0.5, y, 0.35], 2.0);
    else if (step === 3) demoFirmware.moveHand([x, y + 0.3, 0.35], 1.6);
    else demoFirmware.moveHand([x, y, 0], 1.2); // done or cancelled: put it back down
  },
  onVerdict: (status) => badge('badge-preflight', status ? { pass: 'PASS', warn: 'WARN', fail: 'FAIL', na: 'N/A' }[status] : null, status ?? ''),
  onError: showError,
});
const tuning = new TuningView({
  onError: showError,
  onNotice: notice,
  onCounts: (changed, pending) => badge('badge-tuning', pending ? `${pending} staged` : changed ? `${changed} changed` : null, pending ? '' : 'warn'),
});
const params = new ParamsView({ onError: showError, onNotice: notice });
const consoleView = new ConsoleView({
  onCounts: (problems, unseen) => badge('badge-console', problems ? String(problems) : unseen ? String(unseen) : null, problems ? 'fail' : ''),
});

// ------------------------------------------------------------------ tabs

function selectTab(name, focus = false) {
  if (!TABS.includes(name) || $(`t-${name}`).hidden) name = 'overview';
  for (const t of TABS) {
    const tab = $(`t-${t}`);
    const on = t === name;
    tab.setAttribute('aria-selected', String(on));
    tab.tabIndex = on ? 0 : -1;
    $(`tab-${t}`).hidden = !on;
    if (on && focus) tab.focus();
  }
  consoleView.setVisible(name === 'console');
  if (name === 'review') {
    badge('badge-review', null);
    requestAnimationFrame(() => reviewView.draw());
  }
  savePrefs({ tab: name });
  entrance($(`tab-${name}`));
}

/** Let the panel's cards rise in one after another (CSS .entering), once per opening. */
function entrance(panel) {
  panel.querySelectorAll('.card, .dcard').forEach((c, i) => c.style.setProperty('--i', String(Math.min(i, 12))));
  panel.classList.remove('entering');
  void panel.offsetWidth; // restart the animation
  panel.classList.add('entering');
  clearTimeout(panel._entering);
  panel._entering = setTimeout(() => panel.classList.remove('entering'), 1200);
}

for (const t of TABS) $(`t-${t}`).addEventListener('click', () => selectTab(t));
document.querySelector('.tabs').addEventListener('keydown', (e) => {
  const tabs = TABS.filter((t) => !$(`t-${t}`).hidden);
  const i = tabs.findIndex((t) => $(`t-${t}`).getAttribute('aria-selected') === 'true');
  if (e.key === 'ArrowRight') selectTab(tabs[(i + 1) % tabs.length], true);
  else if (e.key === 'ArrowLeft') selectTab(tabs[(i - 1 + tabs.length) % tabs.length], true);
  else return;
  e.preventDefault();
});

// ------------------------------------------------------------------ preferences
// Per-viewer conveniences only; the page works without storage.

function loadPrefs() {
  try {
    return JSON.parse(localStorage.getItem(PREFS_KEY) ?? '{}') ?? {};
  } catch {
    return {};
  }
}

function savePrefs(patch) {
  try {
    const p = { ...loadPrefs(), ...patch };
    localStorage.setItem(PREFS_KEY, JSON.stringify(p));
  } catch {
    // Storage blocked: nothing to remember.
  }
}

function savedConnection() {
  savePrefs({ uri: $('uri').value.trim() });
}

// ------------------------------------------------------------------ flight setup

function applySetup(id, persist = true) {
  if (session?.flight.active) return; // not while the page is flying the drone
  setup = setupById(id);
  for (const b of document.querySelectorAll('#setup-switch [data-setup]')) {
    const on = b.dataset.setup === setup.id;
    b.setAttribute('aria-checked', String(on));
    b.tabIndex = on ? 0 : -1;
  }
  document.body.dataset.setup = setup.id;
  if (setup.id === 'optitrack') as2?.start();
  preflight.setSetup(setup);
  overview.setSetup(setup);
  if (persist) savePrefs({ setup: setup.id });
}

function setupSwitchKeys(e) {
  const ids = Object.keys(SETUPS);
  const i = ids.indexOf(setup.id);
  let next = null;
  if (e.key === 'ArrowRight' || e.key === 'ArrowDown') next = ids[(i + 1) % ids.length];
  else if (e.key === 'ArrowLeft' || e.key === 'ArrowUp') next = ids[(i - 1 + ids.length) % ids.length];
  if (!next) return;
  e.preventDefault();
  applySetup(next);
  document.querySelector(`#setup-switch [data-setup="${next}"]`).focus();
}

// ------------------------------------------------------------------ connection UI

const webusbOk = 'usb' in navigator && window.isSecureContext;
const bridgeUrl = (() => {
  const b = q.get('bridge');
  return b && /^wss?:\/\/(127\.0\.0\.1|localhost)(:\d+)?\/?$/.test(b) ? b : null;
})();

// The Aerostack2 helper (dev/as2_helper.py), for take-off in the OptiTrack setup. Only
// when the page runs on the drone laptop (or ?as2= names one, on this machine).
const as2Url = (() => {
  const a = q.get('as2');
  if (a) return /^wss?:\/\/(127\.0\.0\.1|localhost)(:\d+)?\/?$/.test(a) ? a : null;
  return ['127.0.0.1', 'localhost'].includes(location.hostname) ? AS2_DEFAULT_URL : null;
})();
const realAs2 = as2Url ? new As2Link(as2Url) : null;
/**
 * The helper the page talks to: the real one (dev/as2_helper.py), or during a Multi-mode demo
 * the page's own simulated helper (js/simhelper.js), which plays a swarm flight the way the real
 * one flies it and can reach nothing. Switched by useDemoAs2, never under a flight.
 */
let as2 = realAs2;
let demoAs2 = null;
/** True from handing the radio to Aerostack2 until Flight Deck has it back. */
let as2Handover = false;
/** Aerostack2 holds the Crazyradio for a take-off from this page: nothing here may claim it. */
const radioWithAerostack2 = () => as2Handover && !!as2?.flying;
function refuseWhileAway() {
  if (!radioWithAerostack2()) return false;
  notice('Aerostack2 has the Crazyradio until the flight has landed: Land first.');
  return true;
}
let as2WasFlying = false;
/** How the helper's last flight ended ({flew, text}), shown once Flight Deck has the radio back. */
let as2Outcome = null;

function setUi(state) {
  const idle = state === 'idle';
  $('btn-connect').hidden = !idle;
  $('btn-connect').disabled = !(webusbOk || bridgeUrl);
  $('btn-disconnect').hidden = idle;
  $('uri').disabled = !idle;
  $('btn-demo').disabled = !idle;
  $('demo-scenario').disabled = !idle;
  $('btn-scan').disabled = !idle;
  if (!idle) $('scan-panel').hidden = true;
  $('connect-progress').hidden = state !== 'busy';
  for (const b of document.querySelectorAll('#mode-switch [data-mode]')) b.disabled = !idle;
  $('btn-fleet').disabled = !idle;
  renderConnectLabels();
  renderDock();
}

function setPill(id, cls, text) {
  const p = $(id);
  p.className = `pill ${cls}`;
  p.querySelector('span').textContent = text;
}

function setStep(name) {
  const idx = STEPS.indexOf(name);
  for (const li of $('steps').children) {
    const i = STEPS.indexOf(li.dataset.step);
    li.className = i < idx ? 'done' : i === idx ? 'active' : '';
  }
}

/** Connection progress: fraction null keeps the bar where it is. */
function progress(fraction, label) {
  const p = $('connect-progress');
  if (fraction !== null) p.querySelector('.progress-bar').style.width = `${Math.round(Math.max(0, Math.min(1, fraction)) * 100)}%`;
  if (label !== undefined) p.querySelector('.progress-label').textContent = label;
}

// ------------------------------------------------------------------ connect

async function connect(device, how) {
  showError(null);
  const uri = $('uri').value.trim();
  try {
    parseRadioUri(uri); // validate before touching the hardware
  } catch (e) {
    showError(e.message);
    return;
  }
  savedConnection();
  userCancelled = false;
  mode = how;
  setUi('busy');
  setStep('radio');
  progress(0, 'Opening the Crazyradio…');
  setPill('pill-link', 'busy', 'Connecting…');

  const s = new DiagnosticSession({ device, uri, expectedDecks: preflight.expectedDecks(), setup });
  session = s;
  s.flight.addEventListener('state', () => renderDock());
  const recorder = new PageFlightRecorder(() => ({
    drone: how === 'demo' ? 'demo drone' : uri.split('/').pop(), // the radio address, e.g. E7E7E7E7E7
    setup: setup.id,
    source: how === 'demo' ? 'demo' : 'page',
    how: demoPhase() ? (demoFirmware?.demoFlightKind === 'hover' ? 'Demo take-off (OptiTrack hover, simulated)' : 'Demo flight (mission_autofly.py route)')
      : s.flight.active ? 'Flight Deck take-off (hover)' : 'not started from this page',
  }), onFlightRecorded);
  s.addEventListener('telemetry', (e) => recorder.feed(e.detail, performance.now(), {
    flightState: s.flight.state,
    flightTarget: s.flight.target,
    flightKeys: s.flight.drivable ? s.flight.keysText(performance.now()) : null,
    flightHome: s.flight.home,
    demoPhase: demoPhase(),
    demoKind: demoFirmware?.demoFlightKind,
    demoHeight: demoFirmware?.sup?.demo?.hover,
  }));
  if (how === 'demo') {
    // OptiTrack setup: the page has no position of its own, so the 3D view follows the
    // simulated flight the way it follows Aerostack2's pose in a real one.
    s.addEventListener('telemetry', (e) => {
      const v = e.detail;
      if (!('stateEstimate.x' in v)) return;
      const flying = setup.id === 'optitrack' && !!demoPhase();
      if (flying) {
        overview.showExternal({ x: v['stateEstimate.x'], y: v['stateEstimate.y'], z: v['stateEstimate.z'],
          roll: v['stabilizer.roll'], pitch: v['stabilizer.pitch'], yaw: v['stabilizer.yaw'] }, 'OptiTrack path (simulated)');
      } else if (overview.external) {
        overview.endExternal();
      }
    });
  }
  consoleView.begin();
  s.addEventListener('stage', (e) => {
    setStep(e.detail);
    progress((STEPS.indexOf(e.detail) + 0.15) / STEPS.length);
  });
  s.addEventListener('status', (e) => progress(null, e.detail));
  s.addEventListener('toc', (e) => {
    const { which, n, total, cached } = e.detail;
    const name = which === 'log' ? 'log variable' : 'parameter';
    progress((3 + (which === 'log' ? 0 : 0.5) + 0.5 * (total ? n / total : 1)) / STEPS.length,
      cached ? `Loaded the ${name} table from cache` : `Downloading the ${name} table: ${n} / ${total} (first time only)`);
  });
  s.addEventListener('linkerror', (e) => {
    if (session !== s) return;
    showError(s.flight.state === FlightState.LOST
      ? `Connection lost during a flight. ${s.flight.message} ${e.detail}`
      : `Connection lost: ${e.detail}`);
    teardown();
  });
  s.addEventListener('console', (e) => consoleView.add(e.detail));
  s.addEventListener('param', (e) => {
    tuning.onParam(e.detail.name);
    params.onParam(e.detail.name);
  });

  try {
    await s.connect();
    if (session !== s) return;
    setUi('connected');
    overview.attach(s);
    preflight.attach(s);
    tuning.attach(s);
    params.attach(s);
    const { info } = s.cf;
    notice(how === 'demo'
      ? `Demo: a simulated ${info.deviceType ?? 'Crazyflie'}. Nothing here touches a real drone.`
      : `Connected to ${info.deviceType ?? 'a Crazyflie'}${info.firmware ? `, firmware ${info.firmware}` : ''}.`);
  } catch (e) {
    if (session === s && !userCancelled) showError(e.message);
    if (session === s) await teardown();
  }
}

async function teardown() {
  const s = session;
  session = null;
  mode = null;
  demoFirmware = null;
  overview.detach();
  preflight.detach();
  tuning.detach();
  params.detach();
  setUi('idle');
  setPill('pill-link', '', 'Offline');
  $('pill-batt').hidden = true;
  if (s) {
    try {
      await s.disconnect();
    } catch {
      // Already gone.
    }
  }
}

async function onConnect(e) {
  e?.preventDefault();
  if (refuseWhileAway()) return;
  if (multi) {
    await onConnectFleet();
    return;
  }
  let device;
  try {
    if (bridgeUrl) {
      const { BridgeUsbDevice } = await import('../dev/bridge-device.js');
      lastConnect = { how: 'bridge', makeDevice: () => BridgeUsbDevice.connect(bridgeUrl) };
      device = await lastConnect.makeDevice();
      await connect(device, 'bridge');
      return;
    }
    device = await pickRadio();
    const picked = device;
    lastConnect = { how: 'radio', makeDevice: async () => picked };
  } catch (err) {
    if (err.name === 'NotFoundError') {
      showError('No Crazyradio selected. If none is listed: on Linux add the udev rule, on Windows install the WinUSB driver (Help tab).');
    } else {
      showError(err.message);
    }
    return;
  }
  await connect(device, 'radio');
}

/** The Crazyradio: one this site may already use (no picker), else ask the user to pick. */
async function pickRadio() {
  const allowed = (await navigator.usb.getDevices()).filter((d) => d.vendorId === CRADIO_VID && d.productId === CRADIO_PID);
  if (allowed.length === 1) return allowed[0];
  return (await Crazyradio.request()).dev;
}

// ------------------------------------------------------------------ scan

let scanState = null;
/** The last scan's drones, so the list can be shown again (in either mode) without scanning. */
let scanHits = [];
let scanSimulated = false;

/** For browsers without a radio: the demo's simulated room (sim.js ROOM), every drone a full one. */
function simulatedRoom() {
  return roomDevice(demoScenario($('demo-scenario').value), { latencyMs: 1 });
}

function setScanUi(running) {
  $('btn-scan-stop').hidden = !running;
  $('btn-scan-again').hidden = running;
  $('btn-scan').disabled = running || !!session || !!fleet;
  $('btn-connect').disabled = running || !(webusbOk || bridgeUrl);
  $('btn-demo').disabled = running;
  $('scan-address').disabled = running;
  for (const b of document.querySelectorAll('#mode-switch [data-mode]')) b.disabled = running;
  renderScanList();
}

const scanView = new ScanView({
  onPick: (uri) => {
    $('uri').value = uri;
    savedConnection();
    renderScanList();
  },
  onConnect: (uri) => {
    $('uri').value = uri;
    savedConnection();
    if (scanSimulated) onDemo();
    else onConnect();
  },
  onTick: (uri, on) => {
    fleetList = setSelected(fleetList, uri, on);
    saveFleet();
  },
  onRename: (uri, name) => renameDrone(uri, name),
});

/** The scan list and, in Multi mode, its footer: what is ticked, the config, Connect. */
function renderScanList() {
  scanView.render({ multi, hits: scanHits, fleet: fleetList, current: $('uri').value.trim() });
  $('scan-foot').hidden = !multi;
  const picked = selectedOf(fleetList);
  setText('scan-picked', picked.length ? `${picked.length} ticked: ${picked.map((d) => d.name).join(', ')}` : 'Tick the drones to watch together.');
  $('btn-scan-connect').disabled = !picked.length || !!scanState || (!scanSimulated && !(webusbOk || bridgeUrl));
  setText('btn-scan-connect', picked.length ? `Connect ${picked.length}` : 'Connect');
  $('btn-scan-config').disabled = !picked.length;
}

/** Multi mode: the remembered drones (and the last scan's), without scanning again. */
function openFleetPanel() {
  if (session || fleet) return;
  $('scan-panel').hidden = false;
  if (!scanState) {
    setText('scan-status', scanHits.length ? 'Your drones and the last scan. Scan again to look for drones in range.'
      : 'Your drones. Press Scan again to look for drones in range.');
  }
  renderScanList();
}

async function onScan() {
  if (scanState || refuseWhileAway()) return;
  if (session || fleet) {
    notice('Disconnect first: the Crazyradio does one job at a time.');
    return;
  }
  showError(null);
  const extra = $('scan-address').value.trim().toUpperCase();
  if (extra && !/^[0-9A-F]{10}$/.test(extra)) {
    showError('An address is 10 hexadecimal digits, for example E7E7E7E701.');
    return;
  }
  $('scan-panel').hidden = false;
  scanHits = [];
  scanView.clear();
  $('scan-note').textContent = '';
  let device;
  let simulated = false;
  try {
    if (bridgeUrl) {
      const { BridgeUsbDevice } = await import('../dev/bridge-device.js');
      device = await BridgeUsbDevice.connect(bridgeUrl);
    } else if (webusbOk) {
      device = await pickRadio();
    } else {
      device = simulatedRoom();
      simulated = true;
    }
    scanSimulated = simulated;
  } catch (err) {
    showError(err.name === 'NotFoundError'
      ? 'No Crazyradio selected. If none is listed: on Linux add the udev rule, on Windows install the WinUSB driver (Help tab).'
      : err.message);
    $('scan-status').textContent = 'Not started.';
    return;
  }
  scanState = { cancelled: false };
  setScanUi(true);
  $('scan-status').textContent = simulated
    ? 'Scanning a simulated room: this browser cannot use a Crazyradio.'
    : 'Scanning. Keep the drone switched on and near the radio; results appear as they are found.';
  const bar = $('scan-progress').querySelector('.progress-bar');
  const label = $('scan-progress').querySelector('.progress-label');
  bar.style.width = '0%';
  let count = 0;
  try {
    const res = await scan(device, scanPlan({ address: extra || null }), {
      onFound: (hit) => {
        count += 1;
        scanHits.push(hit);
        renderScanList();
      },
      onProgress: (f, step) => {
        bar.style.width = `${Math.round(f * 100)}%`;
        label.textContent = step ? `${step.rate}, ${step.kind} · ${count} found` : `${count} found`;
      },
      isCancelled: () => scanState.cancelled,
    });
    const stopped = scanState.cancelled;
    const n = res.found.length;
    $('scan-status').textContent = `${stopped ? 'Stopped' : 'Done'}: ${n} drone${n === 1 ? '' : 's'} answered, `
      + `${res.probes} channel and address combinations in ${(res.ms / 1000).toFixed(1)} s${simulated ? ' (simulated)' : ''}.`;
    const notes = [];
    if (res.skippedRates.length) notes.push(`This dongle refused the ${res.skippedRates.join(' and ')} data rate, so it was not scanned.`);
    if (!n && !stopped) {
      notes.push('No drone answered. Is it switched on, within a few metres, and not in use by Aerostack2 or cfclient on another radio? '
        + 'A drone with an unusual address cannot be found by radio: connect it by USB to cfclient (Connect > Configure 2.x) to read or reset its settings.');
    }
    if (n > 1) {
      notes.push(multi
        ? 'Tick the drones to watch together and name them (their Aerostack2 namespaces), then Connect. Identify, on the fleet card, blinks a drone\'s LEDs to tell which is which.'
        : 'Several drones answered. To tell which one is yours, switch it off and scan again: its line disappears. (Multi mode watches several at once, and can blink each one\'s LEDs.)');
    }
    $('scan-note').textContent = notes.join(' ');
  } catch (err) {
    showError(`Scan failed: ${err.message}`);
    $('scan-status').textContent = 'Scan failed.';
  } finally {
    scanState = null;
    setScanUi(false);
  }
}

async function onDemo() {
  if (refuseWhileAway()) return;
  if (multi) {
    await onDemoFleet();
    return;
  }
  let target;
  try {
    target = parseRadioUri($('uri').value);
  } catch (e) {
    showError(e.message);
    return;
  }
  const scenario = demoScenario($('demo-scenario').value);
  // The simulated drone answers on whatever URI is entered, so the demo works
  // without editing the field. latencyMs mimics a real USB round trip.
  const makeDevice = async () => {
    const fw = new SimFirmware(scenario);
    // The simulated student handles the drone only during a hands-on test, so it
    // sits on the floor otherwise (and Take off can be tried).
    fw.actorActive = () => preflight.guidedRunning();
    demoFirmware = fw;
    return new FakeCrazyradioDevice(fw, {
      channel: target.channel,
      datarate: { '250K': 0, '1M': 1, '2M': 2 }[target.datarate],
      address: target.address,
      latencyMs: 1,
    });
  };
  lastConnect = { how: 'demo', makeDevice };
  await connect(await makeDevice(), 'demo');
}

/**
 * The simulated drone as prepared for the selected setup: for OptiTrack, a healthy
 * drone has no Flow deck (and so the firmware picked the complementary estimator
 * at power-up, as measured on crazy01). The faulty drone stays as it is.
 */
function demoScenario(name) {
  if (setup.id !== 'optitrack' || name === 'faulty') return SCENARIOS[name];
  const base = name === 'brushless' ? SCENARIOS.brushlessMocap : SCENARIOS[name];
  return { ...base, decks: { ...base.decks, bcFlow: 0, bcFlow2: 0 }, estimator: 1 };
}

async function onDisconnect() {
  userCancelled = true;
  if (fleet) {
    await teardownFleet();
    notice('Disconnected. The Crazyradio is free for other programs (Aerostack2: launch the swarm now).');
    return;
  }
  await teardown();
  notice('Disconnected. The Crazyradio is free for other programs.');
}

// ------------------------------------------------------------------ status pills

setInterval(() => {
  if (radioWithAerostack2()) {
    setPill('pill-link', 'busy', 'Aerostack2 has the radio');
    $('pill-batt').hidden = true;
    return;
  }
  if (fleet) {
    renderFleet();
    renderFleetPills();
    return;
  }
  const s = session;
  if (!s?.connected) return;
  const quiet = performance.now() - s.link.stats.lastTransferAt;
  if (quiet > 2000) {
    setPill('pill-link', 'fail', `No radio traffic for ${Math.round(quiet / 1000)} s`);
    return;
  }
  const quality = Math.round(s.link.stats.linkQuality * 100);
  const cls = quality >= THRESHOLDS.linkWarn * 100 ? 'good' : quality >= THRESHOLDS.linkFail * 100 ? 'warn' : 'fail';
  setPill('pill-link', mode === 'demo' ? `${cls} demo` : cls, `${mode === 'demo' ? 'Demo' : 'Connected'} · ${quality} %`);
  const v = s.telemetry.get('pm.vbat');
  if (Number.isFinite(v)) {
    $('pill-batt').hidden = false;
    setPill('pill-batt', v >= THRESHOLDS.batteryPassV ? 'good' : v >= THRESHOLDS.batteryFailV ? 'warn' : 'fail', `${v.toFixed(2)} V`);
  }
}, 500);

// ------------------------------------------------------------------ telemetry watchdog
// The drone deletes its log blocks when it hears nothing for 1 s (firmware log.c,
// RADIO_ACTIVITY_TIMEOUT_MS), e.g. while the browser throttles this page in a
// background tab. Telemetry then stops for good unless it is set up again, so
// watch for it while the page is visible, and check at once on coming back.

let restartNotified = 0;

async function telemetryWatchdog() {
  const s = session;
  if (!s?.connected || document.visibilityState !== 'visible' || !s.telemetryStale()) return;
  try {
    if (await s.restartTelemetry() && performance.now() - restartNotified > 30000) {
      restartNotified = performance.now();
      notice('Telemetry restarted: the drone stops streaming after 1 s without hearing from the page (e.g. while this tab was in the background).');
    }
  } catch (e) {
    if (session === s) showError(`Could not restart telemetry: ${e.message}`);
  }
}

/**
 * The radio loop exchanges a packet every few milliseconds. If none went through
 * for 3 s, the browser has paused the page (or the dongle stopped answering):
 * reconnect the same way, which takes under a second with the cached tables.
 */
async function linkWatchdog() {
  const s = session;
  if (!s?.connected || recovering || document.visibilityState !== 'visible') return;
  if (performance.now() - s.link.stats.lastTransferAt < 3000) return;
  const again = lastConnect;
  recovering = true;
  if (s.flight.streaming) {
    showError('The radio link stalled for 3 s during a flight: the drone levelled itself after 0.5 s without commands and cut its motors at 2 s. Check that it is down and unharmed.');
  }
  try {
    notice('The radio link had stopped (the browser paused this page). Reconnecting…');
    await teardown();
    if (again) await connect(await again.makeDevice(), again.how);
  } catch (e) {
    showError(`Reconnecting failed: ${e.message}. Press Connect to try again.`);
  } finally {
    recovering = false;
  }
}

setInterval(() => {
  linkWatchdog();
  telemetryWatchdog();
  fleetWatchdog();
}, 1000);
document.addEventListener('visibilitychange', () => {
  if (document.visibilityState === 'visible') {
    fleetWatchdog();
    linkWatchdog();
    setTimeout(telemetryWatchdog, 300);
  }
});

// ------------------------------------------------------------------ flight dock
// Take off / Land / STOP. The flight itself runs in the radio loop (flight.js);
// this only shows its state and forwards the buttons. Nothing here may block the
// page (no confirm() or alert()): a blocked page stops the hover setpoints, and the
// drone then levels out at 0.5 s and cuts its motors at 2 s.

const DOCK_STATE = {
  [FlightState.IDLE]: 'On the ground',
  [FlightState.ARMING]: 'Arming',
  [FlightState.SPINUP]: 'Armed: props spinning',
  [FlightState.CLIMBING]: 'Climbing',
  [FlightState.HOVERING]: 'Hovering',
  [FlightState.LANDING]: 'Landing',
  [FlightState.SETTLING]: 'Landed',
  [FlightState.STOPPED]: 'Stopped',
  [FlightState.LOST]: 'Link lost',
};
const CONFIRM_MS = 4000;
let takeoffConfirmUntil = 0;
let lastSpaceStop = 0;

function setText(id, text) {
  if ($(id).textContent !== text) $(id).textContent = text;
}

/** The demo route's phase while the simulated drone flies it, else null. */
function demoPhase() {
  return mode === 'demo' ? demoFirmware?.demoFlightPhase ?? null : null;
}

/** Euler angles from Aerostack2's pose quaternion, in the firmware's conventions (degrees, pitch nose-up positive). */
function poseToView(p) {
  const { qx: x, qy: y, qz: z, qw: w } = p;
  const d = 180 / Math.PI;
  const roll = Math.atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y));
  const pitch = Math.asin(Math.max(-1, Math.min(1, 2 * (w * y - z * x))));
  const yaw = Math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z));
  return { x: p.x, y: p.y, z: p.z, roll: roll * d, pitch: -pitch * d, yaw: yaw * d };
}

/**
 * Why Take off cannot hand the drone to Aerostack2 now (OptiTrack setup). Flight
 * Deck checks the drone itself first; mission_autofly.py then checks OptiTrack.
 */
/**
 * Does OptiTrack Take off go through the Aerostack2 helper? Always on the real drone. The
 * demo flies the simulated drone itself, never the real Aerostack2, unless ?as2= names a
 * helper that says it is simulated (as2_helper.py --simulate: tests of the page).
 */
function viaAs2() {
  return mode !== 'demo' || (q.has('as2') && !!as2?.connected && !!as2.status?.simulated);
}

/** What the helper sees of the OptiTrack stream, as mission_autofly.py will judge it. */
function optitrackStreamBlockers(ot) {
  if (!ot) return []; // the helper cannot tell (no mocap4r2_msgs): mission_autofly.py still checks
  if (!ot.stream) {
    return [`OptiTrack data: none on ${ot.topic}. Put this laptop on the arena network, with the arena's OptiTrack `
      + 'stream on; after joining, allow about 10 s (the Aerostack2 helper restarts so that ROS sees the network).'];
  }
  if (!ot.seen) return [`${ot.body} in OptiTrack: the stream has ${ot.bodies.join(', ') || 'no rigid bodies'}. Name the rigid body ${ot.body} in Motive.`];
  if (ot.hz < ot.minHz) return [`OptiTrack at ${ot.minHz} frames/s: only ${ot.hz} of ${ot.body} arrive, and mission_autofly.py refuses that. Arena network by cable?`];
  return [];
}

function optitrackBlockers(now) {
  if (!viaAs2()) return session?.flight ? session.flight.blockers(now, { optitrack: true }) : ['Not connected.'];
  if (!as2) return ['OptiTrack take-off works when Flight Deck runs on the drone laptop (./start.sh): it needs the Aerostack2 helper.'];
  const st = as2.status;
  if (!as2.connected) return ['The Aerostack2 helper is not running: start Flight Deck with ./start.sh.'];
  if (!st.ros) return [`The Aerostack2 helper has no ROS (${st.rosError ?? 'not set up'}): start Flight Deck with ./start.sh.`];
  if (mode !== 'demo' && st.simulated) return ['The Aerostack2 helper runs in --simulate mode: restart it with ./start.sh.'];
  if (st.tmux) return ['Aerostack2 is already running (tmux): stop it first with ./stop_tmuxinator.bash in the brushless folder.'];
  const stream = optitrackStreamBlockers(st.optitrack);
  if (stream.length) return stream;
  return session?.flight ? session.flight.blockers(now, { optitrack: true }) : ['Connect to the drone first: Flight Deck checks it before handing it to Aerostack2.'];
}

const AS2_PHASE = {
  starting: 'Starting Aerostack2', connecting: 'Aerostack2 connecting', preflight: 'Preflight checks',
  landed: 'Landed', aborted: 'Not flying', stopping: 'Stopping Aerostack2',
};
const AS2_STATE = { TAKING_OFF: 'Taking off', FLYING: 'Hovering', LANDING: 'Landing', EMERGENCY: 'STOPPED' };

function setDockState(state, zText) {
  const stateEl = $('fd-state');
  if (stateEl.dataset.state !== state) {
    stateEl.dataset.state = state;
    stateEl.replaceChildren(state, ' ', el('span', { class: 'fd-z' }));
  }
  stateEl.querySelector('.fd-z').textContent = zText;
}

/** The panel while Aerostack2 flies the drone (Flight Deck has no radio then). */
function renderAs2Dock() {
  const st = as2.status;
  const air = st.as2?.state;
  const airborne = ['TAKING_OFF', 'FLYING', 'LANDING'].includes(air);
  let state = AS2_PHASE[st.phase] ?? st.phase;
  if (st.phase === 'preflight' && AS2_STATE[air]) state = AS2_STATE[air];
  const z = st.pose?.z;
  setDockState(state, Number.isFinite(z) ? `${Math.max(0, z).toFixed(2)} m` : '');
  const last = as2.lines[as2.lines.length - 1] ?? st.message;
  setText('fd-detail', driving() ? 'Keyboard: W A S D move · Q E turn · R F height (keys on the 3D view). Space = STOP.'
    : `Aerostack2 · ${last || '…'}`);
  const takeoff = $('btn-takeoff');
  takeoff.disabled = true;
  takeoff.classList.remove('confirm');
  setText('btn-takeoff', 'Take off');
  const ending = ['landed', 'aborted', 'stopping'].includes(st.phase);
  $('btn-land').disabled = ending;
  setText('btn-land', airborne || ending ? 'Land' : 'Cancel');
  $('btn-demoflight').hidden = true;
  $('fd-height').disabled = true;
}

let whySince = 0; // when Take off last became blocked
const WHY_DELAY_MS = 800; // a hiccup in the telemetry must not make the list flash

// The flight panel stays at the bottom right of what is visible, however the page is scrolled
// or zoomed: it is position: fixed, and this measures where it really is and corrects the
// rest. A pinch zoom (trackpad, touch) or a transformed ancestor makes a fixed element slide
// with the page and leave the screen.
let dockShift = { x: 0, y: 0, k: 1 };
function pinDock() {
  const dock = $('flight-dock');
  if (dock.hidden) return;
  const vv = window.visualViewport;
  const root = document.documentElement;
  const zoomed = !!vv && vv.scale > 1.01;
  const k = zoomed ? 1 / vv.scale : 1;
  const right = zoomed ? vv.offsetLeft + vv.width : root.clientWidth;
  const bottom = zoomed ? vv.offsetTop + vv.height : root.clientHeight;
  const css = getComputedStyle(dock);
  const r = dock.getBoundingClientRect();
  const x = dockShift.x + right - parseFloat(css.right) * k - r.right;
  const y = dockShift.y + bottom - parseFloat(css.bottom) * k - r.bottom;
  if (Math.abs(x - dockShift.x) < 1 && Math.abs(y - dockShift.y) < 1 && k === dockShift.k) return;
  const home = !zoomed && Math.abs(x) < 1 && Math.abs(y) < 1;
  dockShift = home ? { x: 0, y: 0, k: 1 } : { x, y, k };
  dock.style.transform = home ? '' : `translate(${x}px, ${y}px) scale(${k})`;
}
for (const ev of ['resize', 'scroll']) {
  window.addEventListener(ev, pinDock, { passive: true });
  window.visualViewport?.addEventListener(ev, pinDock);
}

/** Every reason Take off is gray, listed above the buttons (none: hidden). */
function showWhy(reasons, title = 'Take off is off because:') {
  const now = performance.now();
  if (!reasons.length) whySince = 0;
  else if (!whySince) whySince = now;
  const show = reasons.length > 0 && now - whySince >= WHY_DELAY_MS;
  const box = $('fd-why');
  if (show) {
    setText('fd-why-title', title);
    const text = reasons.join('\n');
    if (box.dataset.text !== text) {
      box.dataset.text = text;
      $('fd-why-list').replaceChildren(...reasons.map((r) => el('li', {}, r)));
    }
  }
  box.hidden = !show;
  // Notices and the page's end keep clear of the dock, however tall the list is.
  const h = `${$('flight-dock').offsetHeight}px`;
  if (document.body.style.getPropertyValue('--dock-h') !== h) document.body.style.setProperty('--dock-h', h);
  pinDock();
}

function renderDock() {
  const s = session;
  const f = s?.flight;
  const as2Flying = !!as2?.flying;
  const swarmUp = swarmOn && (as2.status?.swarm ?? []).some((d) => d.active && isAirborne(d));
  const show = !!s?.connected || as2Flying || swarmOn || !!fleet?.connected;
  const demo = s?.connected ? demoPhase() : null;
  const active = !!f?.active || !!demo || as2Flying || swarmUp;
  $('flight-dock').hidden = !show;
  document.body.classList.toggle('has-dock', show);
  document.body.classList.toggle('flight-active', active);
  // What must wait while the page is flying the drone.
  $('btn-disconnect').disabled = active;
  $('btn-disconnect').title = active ? 'Land first' : '';
  for (const b of document.querySelectorAll('#setup-switch [data-setup]')) b.disabled = active;
  $('instructor').disabled = active;
  const locked = !!s?.connected && f.locked;
  document.body.classList.toggle('flight-locked', locked);
  if (!show) return;
  $('btn-estop').disabled = false;
  if (swarmOn || (as2Flying && !fleet)) showWhy([]);
  if (swarmOn) {
    renderSwarmDock();
    return;
  }
  if (fleet) {
    renderFleetDock();
    return;
  }
  setText('btn-estop', 'STOP');
  if (as2Flying) {
    renderAs2Dock();
    return;
  }

  const now = performance.now();
  const z = s.telemetry.get('stateEstimate.z');
  const optitrack = setup.id === 'optitrack';
  const blockers = f.active ? [] : optitrack ? optitrackBlockers(now) : f.blockers(now);
  const recent = f.message && now - f._t < 6000;

  let state = DOCK_STATE[f.state] ?? f.state;
  let zText = '';
  if (f.state === FlightState.CLIMBING || f.state === FlightState.LANDING) zText = `${f.zCmd.toFixed(2)} m`;
  else if (f.state === FlightState.HOVERING) zText = `${f.target.toFixed(1)} m`;
  if (demo) {
    state = demo;
    zText = Number.isFinite(z) ? `${Math.max(0, z).toFixed(2)} m` : '';
  }
  if (locked && (f.state === FlightState.IDLE || f.state === FlightState.STOPPED)) state = 'Locked';
  setDockState(state, zText);

  const confirming = now < takeoffConfirmUntil && !active && !blockers.length;
  let detail;
  if (demo) {
    detail = demoFirmware.demoFlightKind === 'hover'
      ? 'Simulated: in the OptiTrack setup Aerostack2 flies it (mission_autofly.py --hold). Land, or STOP (Space).'
      : 'Simulated: the route of mission_autofly.py. Land, or STOP (Space).';
  }
  else if (f.drivable) detail = 'Keyboard: W A S D move · Q E turn · R F height, within 1 m. Space = STOP.';
  else if (f.streaming) detail = `Measured ${Number.isFinite(z) ? z.toFixed(2) : '–'} m. Space = STOP.`;
  else if (f.state === FlightState.SETTLING) detail = 'Motors off. Wait a moment before you pick it up or disconnect.';
  else if (f.active) detail = 'Propellers may spin: keep clear. Space = STOP.';
  else if (f.state === FlightState.STOPPED) detail = locked ? 'Motors cut. Switch the drone off and on to fly again.' : f.message;
  else if (locked) detail = 'The drone is locked: switch it off and on to fly again.';
  else if (confirming) detail = 'Propellers clear? Click Confirm within 4 s to take off.';
  else if (recent) detail = f.message;
  else if (blockers.length) detail = `Not ready to take off: ${blockers.length} thing${blockers.length > 1 ? 's' : ''} to fix, listed above.`;
  else if (optitrack && !viaAs2()) detail = `Ready (demo): the simulated drone takes off to ${Number($('fd-height').value).toFixed(1)} m as Aerostack2 would, and hovers until Land or STOP.`;
  else if (optitrack) {
    detail = `Ready: ${as2?.status?.optitrack ? `OptiTrack sees ${as2.status.optitrack.body}. ` : ''}`
      + `Aerostack2 takes off to ${Number($('fd-height').value).toFixed(1)} m (mission_autofly.py) and hovers until Land or STOP.`;
  }
  else detail = `Ready: climbs to ${Number($('fd-height').value).toFixed(1)} m and hovers. Then fly it with the keyboard, until Land or STOP.`;
  setText('fd-detail', detail);
  showWhy(active ? [] : blockers);

  const takeoff = $('btn-takeoff');
  takeoff.disabled = active || blockers.length > 0;
  takeoff.classList.toggle('confirm', confirming);
  setText('btn-takeoff', confirming ? 'Confirm' : 'Take off');
  takeoff.title = blockers.length ? `Take off needs:\n• ${blockers.join('\n• ')}`
    : optitrack ? 'Hands the drone to Aerostack2: starts it, then mission_autofly.py --hold' : 'Arms the drone, spins up for 1 s, then climbs';
  const land = $('btn-land');
  land.disabled = !active || f.state === FlightState.SETTLING;
  setText('btn-land', f.state === FlightState.ARMING || f.state === FlightState.SPINUP || demo === 'Armed: props spinning' ? 'Cancel' : 'Land');
  const demoBtn = $('btn-demoflight');
  demoBtn.hidden = mode !== 'demo';
  demoBtn.disabled = active || f.blockers(now, { optitrack }).length > 0;
  $('fd-height').disabled = active;
}

async function onTakeoff() {
  const now = performance.now();
  if (fleet) {
    // Multi mode: the same two clicks, then the ticked drones go to Aerostack2 together.
    if (now >= takeoffConfirmUntil) {
      takeoffConfirmUntil = now + CONFIRM_MS;
      renderDock();
      setTimeout(renderDock, CONFIRM_MS + 50);
      return;
    }
    takeoffConfirmUntil = 0;
    await onSwarmTakeoff();
    renderDock();
    return;
  }
  const f = session?.flight;
  if (!f) return;
  if (now >= takeoffConfirmUntil) {
    // Two clicks: the first only asks, so a stray click never spins the props.
    takeoffConfirmUntil = now + CONFIRM_MS;
    renderDock();
    setTimeout(renderDock, CONFIRM_MS + 50);
    return;
  }
  takeoffConfirmUntil = 0;
  if (setup.id === 'optitrack') {
    if (!viaAs2()) onDemoOptitrackTakeoff();
    else await onAs2Takeoff();
    renderDock();
    return;
  }
  try {
    await f.takeOff(Number($('fd-height').value));
  } catch (e) {
    showError(e.message);
  }
  renderDock();
}

/** Demo, OptiTrack setup: the simulated drone climbs and hovers the way Aerostack2 would fly it. */
function onDemoOptitrackTakeoff() {
  const why = optitrackBlockers(performance.now());
  if (why.length) {
    showError(why[0]);
    return;
  }
  if (!demoFirmware?.startDemoFlight({ hover: Number($('fd-height').value), mocap: true })) {
    showError('The simulated drone cannot arm right now.');
  }
}

/** OptiTrack: hand the Crazyradio to Aerostack2 and ask the helper to fly. */
async function onAs2Takeoff() {
  const why = optitrackBlockers(performance.now());
  if (why.length) {
    showError(why[0]);
    return;
  }
  const height = Number($('fd-height').value);
  notice('Flight Deck hands the Crazyradio to Aerostack2 for this flight, and takes it back after.');
  userCancelled = true;
  as2Handover = true;
  await teardown();
  if (!as2.takeoff(height)) {
    as2Handover = false;
    showError('Lost the Aerostack2 helper: press Connect and try again.');
  }
}

/** A helper's events count only while it is the one the page talks to. */
function bindAs2(link) {
  link.addEventListener('status', () => { if (link === as2) onAs2Status(); });
  link.addEventListener('error', (e) => {
    if (link !== as2) return;
    showError(e.detail);
    // Take off all refused before the helper took it on: nothing flies, the swarm view goes.
    if (swarmHandover && !swarmHandover.started && !as2.flying) {
      as2Handover = false;
      endSwarmHandover();
    }
  });
  // Flight review: every Aerostack2 flight the helper recorded (Flight Deck's or a script's)
  link.addEventListener('flight', (e) => { if (link === as2) onFlightRecorded(e.detail); });
  link.addEventListener('flights', (e) => { if (link === as2) reviewView.addSaved(e.detail); });
  link.addEventListener('flightlog', (e) => { if (link === as2) reviewView.loaded(e.detail.id, e.detail.log); });
}

/**
 * The Multi-mode demo talks to the page's own simulated helper, the rest of the time to the
 * real one. Never switched while either is flying.
 */
function useDemoAs2(on) {
  if (on && !demoAs2) {
    demoAs2 = new SimAs2Link();
    bindAs2(demoAs2);
  }
  const next = on ? demoAs2 : realAs2;
  if (as2 === next || as2?.flying) return;
  if (as2 === demoAs2) demoAs2.pause();
  as2 = next;
  if (as2 === demoAs2) demoAs2.start();
  if (as2) onAs2Status();
  else {
    // no helper here at all (a hosted page): nothing to watch
    updateSwarm();
    renderDock();
  }
}

/** Helper status: follow the flight in the 3D view, and take the radio back after it. */
// ------------------------------------------------------------------ swarm monitor
// Every Aerostack2 drone the helper hears (dev/as2_helper.py, from /<name>/platform/info),
// whoever flies it: one card each, all of them in the 3D view, the closest pair, STOP and
// Land per drone and for all. Shown with two or more drones, or one flown by a script.
let swarmOn = false;
let swarmFocus = null;
const swarmColors = new SwarmColors();
const swarmView = new SwarmView({
  onLand: (name) => as2?.swarmLand(name),
  onStop: (name) => as2?.swarmStop(name),
  onFocus: (name) => {
    swarmFocus = name;
    updateSwarm();
  },
});

// Multi mode's Take off all, from the press until the fleet has the radio again: the swarm view
// stays up all along, so the picture never drops to an empty stage. A drone Aerostack2 has not
// reported yet waits where it stood in the lineup; after the flight, the drones stay as last
// reported until the fleet is back.
let swarmHandover = null; // {names, setup, batteries: {name: V}, seen: Map name -> helper entry, flew}

/** The helper's drones, with the handed-over ones it does not report (yet, or any more). */
function swarmDrones(st) {
  const live = st?.swarm ?? [];
  const h = swarmHandover;
  if (!h) return live;
  for (const d of live) h.seen.set(d.name, d);
  if (as2?.flying) h.started = true; // the helper has taken the flight on
  if (live.some((d) => h.names.includes(d.name) && isAirborne(d))) h.flew = true;
  const byName = new Map(live.map((d) => [d.name, d]));
  return [
    ...h.names.map((name) => byName.get(name) ?? h.seen.get(name)
      ?? { name, waiting: true, active: false, state: null, battery: h.batteries[name], setup: h.setup }),
    ...live.filter((d) => !h.names.includes(d.name)),
  ];
}

function endSwarmHandover() {
  if (!swarmHandover) return;
  swarmHandover = null;
  updateSwarm();
}

function updateSwarm() {
  const st = as2?.status;
  const drones = swarmDrones(st);
  // While the fleet has the radio, Aerostack2 drones on the floor are no swarm to watch (their
  // Aerostack2 is stopping after the flight): the fleet's lineup stays.
  const fleetFirst = !!fleet && !st?.swarmFlight && !drones.some((d) => isAirborne(d));
  const on = !!swarmHandover || (swarmMode(st) && !fleetFirst);
  if (on !== swarmOn) {
    swarmOn = on;
    document.body.classList.toggle('swarm', on);
    if (!on) {
      overview.endSwarm();
      swarmFocus = null;
    }
    renderDock();
  }
  if (!on) return;
  const theme = document.documentElement.dataset.theme === 'light' ? 'light' : 'dark';
  const colorOf = (name) => swarmColors.color(name, theme);
  if (swarmFocus && !drones.some((d) => d.name === swarmFocus)) swarmFocus = null;
  const sep = separation(drones);
  swarmView.render(drones, sep, colorOf, swarmFocus);
  overview.showSwarm(drones.map((d) => {
    const p = dronePose(d);
    const v = p ? poseToView(d.pose) : null;
    return {
      name: d.name, color: colorOf(d.name), pos: p?.pos ?? null, yaw: v?.yaw ?? 0, roll: v?.roll, pitch: v?.pitch,
      state: d.waiting ? 'WAITING' : d.active ? d.state : 'LOST', stale: !d.waiting && (!p || !(d.poseAge <= SWARM.poseStaleS)),
      waiting: !!d.waiting,
      // Flow-deck drones measure from where each started: no shared frame (the helper's setup until it knows)
      ownFrame: (d.setup ?? (swarmHandover?.names.includes(d.name) ? swarmHandover.setup : null)) === 'flow',
    };
  }), swarmFocus, sep.trusted ? sep.closest : null);
}

/** The flight panel in swarm mode: how many fly, the closest pair, LAND ALL and STOP ALL. */
function renderSwarmDock() {
  const st = as2?.status;
  const drones = swarmDrones(st);
  const up = drones.filter((d) => d.active && isAirborne(d));
  const h = swarmHandover;
  // Take off all, before the climb (Aerostack2 starting, connecting, the preflight checks) and
  // after the landing (Aerostack2 stopping, the fleet reconnecting).
  // (The script's phase stays 'preflight' until it ends, the flight included; the helper's
  // status can lag its request by a tick.)
  const ended = ['landed', 'aborted', 'stopping'].includes(st?.phase) || (!!h?.started && !as2?.flying);
  const before = !!h && !h.flew && !up.length && !ended;
  const after = !!h && !up.length && !before;
  const last = as2?.lines?.[as2.lines.length - 1] ?? st?.message;
  if (before || after) {
    const done = after && !as2?.flying;
    const state = before ? AS2_PHASE[st?.phase] ?? 'Starting Aerostack2'
      : st?.phase === 'stopping' ? AS2_PHASE.stopping : h.flew ? 'Landed' : 'Not flying';
    setDockState(state, '');
    setText('fd-detail', done ? 'Flight Deck takes the Crazyradio back and reconnects the fleet…' : `Aerostack2 · ${last || '…'}`);
  } else {
    setDockState(`Swarm: ${up.length} in the air`, '');
    const sep = separation(drones);
    const c = sep.closest;
    setText('fd-detail', !sep.trusted ? 'Separation unknown: these drones fly on their own estimates. Space = STOP ALL.'
      : c ? `${c.level === 'danger' ? 'TOO CLOSE' : c.level === 'warn' ? 'Close' : 'Closest'}: ${c.a}–${c.b} ${c.d.toFixed(2)} m. Space = STOP ALL.`
        : `${drones.filter((d) => d.active).length} drones heard from. Space = STOP ALL.`);
  }
  const takeoff = $('btn-takeoff');
  takeoff.disabled = true;
  takeoff.classList.remove('confirm');
  takeoff.title = 'Swarms are launched by their mission script; Flight Deck watches them, and lands or stops them';
  setText('btn-takeoff', 'Take off');
  // Before the climb, Land all is the take-off's Cancel (the script's one Ctrl+C, as for one drone).
  $('btn-land').disabled = !(up.length || before);
  setText('btn-land', before ? 'Cancel' : 'Land all');
  setText('btn-estop', 'STOP ALL');
  $('btn-demoflight').hidden = true;
  $('fd-height').disabled = true;
}

function onAs2Status() {
  const st = as2.status;
  const flying = as2.flying;
  updateSwarm();
  if (flying && st?.pose && !swarmOn) overview.showExternal(poseToView(st.pose));
  if (as2WasFlying && !flying) {
    overview.endExternal();
    as2Outcome = st?.result ?? null;
    if (!st) {
      showError('Lost the Aerostack2 helper during the flight. A running helper lands the drone when the page goes away; if the helper itself stopped, mission_autofly.py lands by itself within 120 s, or now with: pkill -INT -f mission_autofly.py');
    }
    if (st?.radioFree && as2Handover && !session && !fleet) reconnectAfterAs2();
    else endSwarmHandover();
  } else if (!st && swarmHandover) {
    endSwarmHandover(); // the helper went away before the flight began
  }
  as2WasFlying = flying;
  renderDock();
}

async function reconnectAfterAs2() {
  as2Handover = false;
  if (!lastConnect || recovering) {
    endSwarmHandover();
    showAs2Outcome();
    return;
  }
  recovering = true;
  try {
    notice('Aerostack2 stopped: Flight Deck has the Crazyradio again.');
    if (lastConnect.fleet) {
      if (!multi) setMode('multi');
      await connectFleet(await lastConnect.makeDevice(), lastConnect.how, selectedOf(fleetList));
    } else {
      await connect(await lastConnect.makeDevice(), lastConnect.how);
    }
    showAs2Outcome(); // after connect(), which clears the error banner
  } catch (e) {
    showError(`Reconnecting after the flight failed: ${e.message}. Press Connect.`);
  } finally {
    recovering = false;
    endSwarmHandover(); // the fleet did not come back: the swarm view goes too
  }
}

/** A take-off that never left the ground says why, until the next connect or take-off. */
function showAs2Outcome() {
  const r = as2Outcome;
  as2Outcome = null;
  if (r && !r.flew) showError(`Did not take off: ${r.text}`);
}

function onLand() {
  if (swarmOn) as2.swarmLand(); // LAND ALL
  else if (as2?.flying) as2.land();
  else if (demoPhase()) demoFirmware.landDemoFlight();
  else session?.flight.land('Landing');
  renderDock();
}

function onDemoFlight() {
  const s = session;
  if (mode !== 'demo' || !demoFirmware || !s?.connected) return;
  const optitrack = setup.id === 'optitrack';
  const why = s.flight.blockers(performance.now(), { optitrack });
  if (why.length) {
    showError(why[0]);
    return;
  }
  takeoffConfirmUntil = 0;
  if (!demoFirmware.startDemoFlight({ mocap: optitrack })) showError('The simulated drone cannot arm right now.');
  renderDock();
}

function onEstop(source = 'STOP') {
  if (fleet && !swarmOn && !as2?.flying) {
    takeoffConfirmUntil = 0;
    const hit = fleet.stop();
    if (hit.length) notice(`STOP sent to ${hit.join(', ')}: motors cut; power-cycle them before flying again.`);
    renderDock();
    return;
  }
  if (swarmOn) {
    takeoffConfirmUntil = 0;
    as2.swarmStop(); // STOP ALL: every drone's kill switch, at once
    renderDock();
    return;
  }
  if (as2?.flying) {
    takeoffConfirmUntil = 0;
    as2.stop(); // Aerostack2's kill switch, published by the helper
    renderDock();
    return;
  }
  const s = session;
  if (!s?.cf) return;
  takeoffConfirmUntil = 0;
  s.flight.stop(source);
  renderDock();
}

// While the page flies the drone, Space is STOP, wherever the focus is: it must
// not type a space or press a focused button (buttons fire on Space's keyup).
window.addEventListener('keydown', (e) => {
  if (e.code !== 'Space' && e.key !== ' ') return;
  if (!session?.flight.active && !demoPhase() && !as2?.flying && !swarmOn && !fleetUp()) return;
  e.preventDefault();
  e.stopImmediatePropagation();
  if (e.repeat) return;
  lastSpaceStop = performance.now();
  onEstop('STOP (Space)');
}, true);
window.addEventListener('keyup', (e) => {
  if ((e.code === 'Space' || e.key === ' ') && performance.now() - lastSpaceStop < 2000) {
    e.preventDefault();
    e.stopImmediatePropagation();
  }
}, true);

setInterval(renderDock, 200);

// ------------------------------------------------------------------ Multi mode
// Several drones live at once on one Crazyradio (fleet.js): pick them in the scan (ticks
// and names), watch them on the fleet card (battery, state, link, attitude), blink one to
// find it, and copy the lines Aerostack2's config needs to fly them. Flight Deck flies none
// of them here; Single mode (one drone, every tab) is one click away.

function setMode(m, persist = true) {
  if (session || fleet || scanState) return; // one job at a time: disconnect first
  multi = m === 'multi';
  document.body.classList.toggle('multi', multi);
  for (const b of document.querySelectorAll('#mode-switch [data-mode]')) {
    const on = (b.dataset.mode === 'multi') === multi;
    b.setAttribute('aria-checked', String(on));
    b.tabIndex = on ? 0 : -1;
  }
  $('uri').closest('.uri-field').hidden = multi;
  $('btn-fleet').hidden = !multi;
  $('demo-scenario').hidden = multi;
  renderConnectLabels();
  renderScanList();
  renderMultiNotes();
  if (persist) savePrefs({ mode: multi ? 'multi' : 'single' });
}

function modeSwitchKeys(e) {
  if (!['ArrowRight', 'ArrowDown', 'ArrowLeft', 'ArrowUp'].includes(e.key)) return;
  e.preventDefault();
  setMode(multi ? 'single' : 'multi');
  document.querySelector(`#mode-switch [data-mode="${multi ? 'multi' : 'single'}"]`).focus();
}

function renderConnectLabels() {
  const picked = selectedOf(fleetList);
  setText('btn-connect', multi && picked.length ? `Connect ${picked.length}` : 'Connect');
  setText('btn-fleet', picked.length ? `${picked.length} drone${picked.length === 1 ? '' : 's'}: ${picked.map((d) => d.name).join(', ')}`
    : 'No drones ticked: Scan');
}

function saveFleet() {
  savePrefs({ fleet: fleetList });
  renderConnectLabels();
  renderScanList();
  renderMultiNotes();
}

/** Rename the drone at `uri` everywhere: the remembered list, the live fleet, the scan list. */
function renameDrone(uri, name) {
  try {
    fleetList = rename(fleetList, uri, name);
  } catch (e) {
    showError(e.message);
    return false;
  }
  showError(null);
  const m = fleet?.members.find((x) => uriKey(x.uri) === uriKey(uri));
  if (m) {
    if (fleetFocus === m.name) fleetFocus = name;
    m.name = name;
  }
  saveFleet();
  renderFleet();
  return true;
}

const fleetView = new FleetView({
  onFocus: (name) => {
    fleetFocus = name;
    renderFleet();
  },
  onIdentify: (name) => {
    fleet?.identify(name).catch((e) => showError(e.message));
    renderFleet();
  },
  onStop: (name) => {
    if (fleet?.stop([name]).length) notice(`STOP sent to ${name}: motors cut; power-cycle it before flying again.`);
  },
  onRetry: (name) => fleet?.reconnect(name),
  onRename: (uri, name) => renameDrone(uri, name),
});

const fleetUp = () => !!fleet && fleet.live.some(isUp);

// A click on a swarm drone in the 3D view follows it, as a click on its card does.
overview.onSwarmPick = (name) => {
  swarmFocus = swarmFocus === name ? null : name;
  updateSwarm();
};

overview.onFleetPick = (uri) => {
  const m = fleet?.members.find((x) => x.uri === uri);
  if (!m) return;
  fleetFocus = m.name;
  renderFleet();
};

/** The drone the 3D view follows: the one clicked, else the first live one. */
function fleetShown() {
  if (!fleet) return null;
  return (fleetFocus && fleet.member(fleetFocus)) || fleet.live[0] || null;
}

/** What the 3D view shows in Multi mode: every drone side by side, and the one followed. */
function fleetScene() {
  if (!fleet) return { drones: [], focus: null };
  const theme = document.documentElement.dataset.theme === 'light' ? 'light' : 'dark';
  const drones = fleet.members.map((m) => ({
    key: m.uri, name: m.name, color: swarmColors.color(m.name, theme), state: m.state, blinking: !!m.identifying,
    roll: m.values['stabilizer.roll'], pitch: m.values['stabilizer.pitch'], yaw: m.values['stabilizer.yaw'],
  }));
  const shown = fleetShown();
  return { drones, focus: shown ? drones.find((d) => d.key === shown.uri) : null };
}

function renderFleet() {
  const f = fleet;
  if (!f) return;
  if (fleetFocus && !f.member(fleetFocus)) fleetFocus = null;
  const theme = document.documentElement.dataset.theme === 'light' ? 'light' : 'dark';
  fleetView.render(f.members, { colorOf: (name) => swarmColors.color(name, theme), focus: fleetShown()?.name ?? null });
}

let fleetRenderQueued = false;
function scheduleFleetRender() {
  if (fleetRenderQueued) return;
  fleetRenderQueued = true;
  requestAnimationFrame(() => {
    fleetRenderQueued = false;
    renderFleet();
  });
}

function renderFleetPills() {
  const live = fleet.live;
  if (!live.length) {
    setPill('pill-link', 'busy', fleet.members.some((m) => m.state === 'connecting' || m.state === 'waiting') ? 'Fleet · connecting…' : 'Fleet · none answered');
    $('pill-batt').hidden = true;
    return;
  }
  const q = Math.round(Math.min(...live.map((m) => m.link.stats.linkQuality)) * 100);
  const cls = q >= THRESHOLDS.linkWarn * 100 ? 'good' : q >= THRESHOLDS.linkFail * 100 ? 'warn' : 'fail';
  setPill('pill-link', mode === 'demo' ? `${cls} demo` : cls, `${mode === 'demo' ? 'Demo' : 'Fleet'} · ${live.length}/${fleet.members.length} · ${q} %`);
  const batts = live.filter((m) => Number.isFinite(m.values['pm.vbat'])).sort((a, b) => a.values['pm.vbat'] - b.values['pm.vbat']);
  if (batts.length) {
    const v = batts[0].values['pm.vbat'];
    $('pill-batt').hidden = false;
    setPill('pill-batt', v >= THRESHOLDS.batteryPassV ? 'good' : v >= THRESHOLDS.batteryFailV ? 'warn' : 'fail', `${batts[0].name} ${v.toFixed(2)} V`);
  }
}

/** The flight panel in Multi mode: Take off all (through Aerostack2), and STOP ALL for drones something else has up. */
function renderFleetDock() {
  const f = fleet;
  const up = f.live.filter(isUp);
  const unknown = f.live.some((m) => !Number.isFinite(m.values['supervisor.info']));
  const now = performance.now();
  const blockers = swarmTakeoffBlockers();
  const confirming = now < takeoffConfirmUntil && !blockers.length;
  const n = f.members.length;
  const h = Number($('fd-height').value).toFixed(1);
  setDockState(`Fleet: ${f.live.length} of ${n} live`, '');
  let detail;
  if (up.length) detail = `${up.map((m) => m.name).join(', ')} ${up.length === 1 ? 'is' : 'are'} armed or flying, not by Flight Deck. Space = STOP ALL.`;
  else if (confirming) detail = `Propellers clear, all ${n} at least 1 m apart? Click Confirm within 4 s: they take off together to ${h} m.`;
  else if (blockers.length) detail = `Not ready to take off: ${blockers.length} thing${blockers.length > 1 ? 's' : ''} to fix, listed above.`;
  else detail = `Ready: Flight Deck hands the radio to Aerostack2, which takes the ${n} off together to ${h} m and holds them until Land all or STOP ALL.`;
  setText('fd-detail', detail);
  const takeoff = $('btn-takeoff');
  showWhy(up.length ? [] : blockers, 'Take off all is off because:');
  takeoff.disabled = blockers.length > 0 || up.length > 0;
  takeoff.classList.toggle('confirm', confirming);
  setText('btn-takeoff', confirming ? 'Confirm' : 'Take off all');
  takeoff.title = blockers.length ? `Take off all needs:\n• ${blockers.join('\n• ')}`
    : 'Hands the drones to Aerostack2 (dev/swarm_hold.py): they take off together, hover, and land on Land all';
  $('btn-land').disabled = true;
  setText('btn-land', 'Land');
  setText('btn-estop', 'STOP ALL');
  // Only for a drone that is up (or whose firmware cannot say): a STOP locks a drone until it is power-cycled.
  $('btn-estop').disabled = !up.length && !unknown;
  $('btn-demoflight').hidden = true;
  $('fd-height').disabled = false;
}

// dev/swarm_hold.py's (and mission_autofly.py's) battery minimum, checked here first.
const SWARM_MIN_BATTERY_V = 3.7;

/**
 * Why Multi mode's Take off all cannot hand these drones to Aerostack2 now. The helper and
 * dev/swarm_hold.py check again (connection, state, battery, OptiTrack, separation).
 */
function swarmTakeoffBlockers() {
  const f = fleet;
  if (!f) return ['Connect the drones first.'];
  const out = [];
  const absent = f.members.filter((m) => m.state !== 'live');
  if (absent.length) {
    const one = absent.length === 1;
    out.push(`${absent.map((m) => m.name).join(', ')} ${one ? 'is' : 'are'} not connected: switch ${one ? 'it' : 'them'} on, or untick ${one ? 'it' : 'them'} in the scan.`);
  }
  for (const m of f.live) {
    const v = m.values;
    const sup = v['supervisor.info'];
    if (!Number.isFinite(v['pm.vbat'])) out.push(`${m.name}: no battery reading yet.`);
    else if (v['pm.vbat'] < SWARM_MIN_BATTERY_V) out.push(`${m.name}: battery ${v['pm.vbat'].toFixed(2)} V is below ${SWARM_MIN_BATTERY_V} V: charge it.`);
    if (Number.isFinite(sup)) {
      if (isUp(m)) out.push(`${m.name} is already armed or flying.`);
      else if (!(sup & 1)) out.push(`${m.name} cannot be armed (${memberStatus(m).text}): check it on its own (Open alone).`);
    }
    if (setup.id === 'flow' && !(m.decks ?? []).some((d) => /^Flow deck/.test(d))) {
      out.push(`${m.name} has no Flow deck, which the Flow deck setup flies on.`);
    }
  }
  const st = as2?.status;
  if (setup.id === 'optitrack' && st?.optitrack?.rates) {
    for (const m of f.members) {
      const hz = st.optitrack.rates[m.name] ?? 0;
      if (hz < (st.optitrack.minHz ?? 30)) out.push(`OptiTrack: ${m.name} ${hz ? `at ${hz} frames/s` : 'is not in the stream'}: its rigid body must be named ${m.name} in Motive.`);
    }
  }
  if (!as2) {
    out.push('The swarm take-off goes through the Aerostack2 helper: run Flight Deck with ./start.sh on the drone laptop.');
  } else if (!as2.connected) {
    out.push(mode === 'demo' ? 'The demo\'s swarm take-off needs the simulated Aerostack2 helper: start Flight Deck with ./start.sh demo.'
      : 'The Aerostack2 helper is not running: start Flight Deck with ./start.sh.');
  } else {
    if (mode === 'demo' && !st.simulated) out.push('This Aerostack2 helper flies real drones, and the demo never starts the real Aerostack2: run ./start.sh demo for the demo.');
    if (mode !== 'demo' && st.simulated) out.push('The Aerostack2 helper runs in --simulate mode: restart Flight Deck with ./start.sh.');
    if (!st.ros) out.push(`The Aerostack2 helper has no ROS (${st.rosError ?? 'not set up'}): start Flight Deck with ./start.sh.`);
    if (as2.flying) out.push('Aerostack2 is already flying.');
  }
  return out;
}

/** Multi mode: hand the Crazyradio to Aerostack2 and ask the helper to fly the ticked drones together. */
async function onSwarmTakeoff() {
  const why = swarmTakeoffBlockers();
  if (why.length) {
    showError(why[0]);
    return;
  }
  const link = as2; // chosen before the hand-over: the demo's own, or the real helper
  const drones = fleet.members.map(({ name, uri, values }) => (link === demoAs2
    ? { name, uri, battery: values['pm.vbat'] } : { name, uri }));
  const height = Number($('fd-height').value);
  notice(`Flight Deck hands the Crazyradio to Aerostack2 for ${drones.length} drones, and takes it back after.`);
  userCancelled = true;
  as2Handover = true;
  // The swarm view takes over from the lineup (the camera zooms out to the room) before the
  // fleet lets go of the radio; the drone followed stays followed.
  swarmHandover = {
    names: drones.map((d) => d.name), setup: setup.id, seen: new Map(), flew: false,
    batteries: Object.fromEntries(fleet.members.map((m) => [m.name, m.values['pm.vbat']])),
  };
  swarmFocus = fleetFocus;
  updateSwarm();
  await teardownFleet();
  if (!link.swarmTakeoff(drones, height, setup.id)) {
    as2Handover = false;
    endSwarmHandover();
    showError('Lost the Aerostack2 helper: press Connect and try again.');
  }
}

/** Multi mode, Connect: the ticked drones, on the Crazyradio (or the dev bridge). */
async function onConnectFleet() {
  const members = selectedOf(fleetList);
  if (!members.length) {
    openFleetPanel();
    showError('Tick the drones to watch first: Scan, then tick them in the list.');
    return;
  }
  let how;
  let makeDevice;
  try {
    if (bridgeUrl) {
      const { BridgeUsbDevice } = await import('../dev/bridge-device.js');
      how = 'bridge';
      makeDevice = () => BridgeUsbDevice.connect(bridgeUrl);
    } else {
      const picked = await pickRadio();
      how = 'radio';
      makeDevice = async () => picked;
    }
  } catch (err) {
    showError(err.name === 'NotFoundError'
      ? 'No Crazyradio selected. If none is listed: on Linux add the udev rule, on Windows install the WinUSB driver (Help tab).'
      : err.message);
    return;
  }
  lastConnect = { how, makeDevice, fleet: true };
  await connectFleet(await makeDevice(), how, members);
}

/**
 * Multi mode, Demo: the simulated room's swarm (its four drones on channel 85), ticked if
 * they were not, with any other drones of the room already ticked. From the scan list
 * (onlyTicked), exactly the drones ticked there.
 */
async function onDemoFleet({ onlyTicked = false } = {}) {
  if (realAs2?.flying || (realAs2?.status?.swarm ?? []).some((d) => d.active && isAirborne(d))) {
    showError('Real drones are in the air (the swarm monitor shows them): the demo waits until they have landed.');
    return;
  }
  useDemoAs2(true);
  if (!onlyTicked) {
    for (const d of ROOM.filter((r) => r.channel === 85)) fleetList = setSelected(fleetList, `radio://0/85/2M/${d.address}`, true);
    saveFleet();
  }
  const makeDevice = async () => simulatedRoom();
  lastConnect = { how: 'demo', makeDevice, fleet: true };
  await connectFleet(await makeDevice(), 'demo', selectedOf(fleetList));
}

async function connectFleet(device, how, members) {
  showError(null);
  userCancelled = false;
  mode = how;
  fleetFocus = null;
  const f = new FleetSession({ device, members });
  fleet = f;
  setUi('busy');
  $('steps').hidden = true;
  progress(0, `Opening the Crazyradio for ${members.length} drone${members.length === 1 ? '' : 's'}…`);
  setPill('pill-link', 'busy', 'Connecting…');
  f.addEventListener('member', () => {
    if (fleet !== f) return;
    renderFleet();
    renderMultiNotes();
  });
  f.addEventListener('telemetry', () => {
    if (fleet === f) scheduleFleetRender();
  });
  f.addEventListener('radioerror', (e) => {
    if (fleet !== f) return;
    showError(`Connection lost: ${e.detail}`);
    teardownFleet();
  });
  try {
    await f.connect({
      // The dongle is open: show the fleet now, each drone's row filling in as it connects.
      onRadio: () => {
        if (fleet !== f) return;
        // Back from Take off all: the drones glide from where they landed into the lineup.
        endSwarmHandover();
        setUi('connected');
        document.body.classList.add('fleet');
        overview.showFleet(fleetScene);
        renderFleet();
      },
    });
    if (fleet !== f) return;
    const live = f.live.length;
    if (!live) showError('None of the ticked drones answered. Are they switched on, and are their addresses right? Scan finds them.');
    else {
      notice(how === 'demo'
        ? `Demo: watching ${live} simulated drone${live === 1 ? '' : 's'} (${f.live.map((m) => m.name).join(', ')}). Nothing here touches a real drone.`
        : `Watching ${live} of ${members.length} drones on one Crazyradio.`);
    }
  } catch (e) {
    if (fleet === f && !userCancelled) showError(e.message);
    if (fleet === f) await teardownFleet();
  } finally {
    $('steps').hidden = false;
  }
}

async function teardownFleet() {
  const f = fleet;
  const wasDemo = mode === 'demo';
  fleet = null;
  mode = null;
  fleetFocus = null;
  document.body.classList.remove('fleet');
  overview.endFleet();
  fleetView.clear();
  setUi('idle');
  setPill('pill-link', '', 'Offline');
  $('pill-batt').hidden = true;
  renderMultiNotes();
  if (f) {
    try {
      await f.disconnect();
    } catch {
      // Already gone.
    }
  }
  // The demo over (not handed to the demo's Aerostack2): back to the real helper.
  if (wasDemo && !as2Handover) useDemoAs2(false);
}

/**
 * A drone's telemetry stops when the firmware drops its log block (1 s without a packet,
 * e.g. while this tab was in the background): set it up again. If the shared radio loop
 * itself stopped for 3 s, reconnect the fleet the same way.
 */
async function fleetWatchdog() {
  const f = fleet;
  if (!f?.connected || recovering || document.visibilityState !== 'visible') return;
  if (f.live.length && performance.now() - f.shared.stats.lastTransferAt > 3000) {
    const again = lastConnect;
    const members = f.members.map(({ name, uri }) => ({ name, uri }));
    recovering = true;
    try {
      notice('The radio link had stopped (the browser paused this page). Reconnecting the fleet…');
      await teardownFleet();
      if (again?.fleet) await connectFleet(await again.makeDevice(), again.how, members);
    } catch (e) {
      showError(`Reconnecting failed: ${e.message}. Press Connect to try again.`);
    } finally {
      recovering = false;
    }
    return;
  }
  for (const m of f.live) if (f.stale(m)) f.restartTelemetry(m).catch(() => {});
}

/** On the tabs that work with one drone: what Multi mode means there, and a way to open one. */
function renderMultiNotes() {
  const drones = fleet ? fleet.members.map(({ name, uri }) => ({ name, uri })) : selectedOf(fleetList);
  for (const box of document.querySelectorAll('[data-multi-note]')) {
    box.hidden = !multi;
    if (!multi) continue;
    box.replaceChildren(
      el('span', {}, `Multi mode watches several drones at once. ${box.dataset.multiNote} works with one drone: `),
      ...(drones.length
        ? drones.map((d) => el('button', { class: 'btn btn-small', type: 'button', onclick: () => openAlone(d) }, `Open ${d.name} alone`))
        : [el('span', {}, 'switch to Single mode.')]),
    );
  }
}

/** From Multi mode to one drone: leave the fleet, switch to Single, connect to that drone. */
async function openAlone(d) {
  const demo = mode === 'demo' || (!fleet && !webusbOk && !bridgeUrl);
  if (fleet) {
    userCancelled = true;
    await teardownFleet();
  }
  setMode('single');
  $('uri').value = d.uri;
  savedConnection();
  if (demo) await onDemo();
  else await onConnect();
}

/** The drones as the lines Aerostack2's config needs (fleetstore.js as2Config), to copy. */
function showAs2Config(drones) {
  if (!drones.length) {
    showError('Tick the drones first: Scan, then tick them.');
    return;
  }
  $('as2-config').textContent = as2Config(drones, { setup: setup.id });
  setText('as2-dialog-note', 'For CW2\'s real drones (challenge_multi_drone). Their names become the Aerostack2 namespaces, '
    + `so the swarm cards here show the same ones in flight.${setup.id === 'optitrack' ? ' OptiTrack: fill in each rigid body.' : ''}`);
  setText('btn-as2-copy', 'Copy');
  $('as2-dialog').showModal();
}

async function copyAs2Config() {
  try {
    await navigator.clipboard.writeText($('as2-config').textContent);
    setText('btn-as2-copy', 'Copied');
  } catch {
    // No clipboard here (permissions, an old browser): select the text instead.
    const r = document.createRange();
    r.selectNodeContents($('as2-config'));
    getSelection().removeAllRanges();
    getSelection().addRange(r);
    setText('as2-dialog-note', 'This browser blocked the clipboard: the text is selected, press Ctrl+C.');
  }
}

// ------------------------------------------------------------------ keyboard driving
// W/S forward/back and A/D left/right in the drone's own directions, R/F up/down, Q/E turn.
// The page only says which keys are down: mission_autofly.py --drive sets the speeds, keeps
// the drone within 1 m of its take-off point and 0.3 to 1.0 m high, and counts a key state
// older than 0.3 s as released (so a page that stops sending stops the drone). In the Flow
// deck setup the page flies the drone itself: flight.js DRIVE holds the same limits.
const DRIVE_KEYS = Object.freeze({
  KeyW: ['fwd', 1], KeyS: ['fwd', -1], KeyA: ['left', 1], KeyD: ['left', -1],
  KeyR: ['up', 1], KeyF: ['up', -1], KeyQ: ['turn', 1], KeyE: ['turn', -1],
});
const DRIVE_REPEAT_MS = 100;
const driveHeld = new Set();
let driveSent = '0 0 0 0';
let driveSentAt = 0;

/** Do keys drive now? From the script's "Keyboard driving on" until Land, STOP or the end. */
function driving() {
  return drivingHere() || (!!as2?.flying && !!as2.status?.drive);
}

/** ...on the page's own flight (Flow deck setup), not Aerostack2's. */
function drivingHere() {
  return !fleet && !!session?.flight.drivable;
}

/** Tell the helper which keys are down: on every change, and every 100 ms while one is held. */
function sendDrive(force = false) {
  const c = { fwd: 0, left: 0, up: 0, turn: 0 };
  for (const code of driveHeld) c[DRIVE_KEYS[code][0]] += DRIVE_KEYS[code][1];
  const text = `${c.fwd} ${c.left} ${c.up} ${c.turn}`;
  const now = performance.now();
  if (force || text !== driveSent || (text !== '0 0 0 0' && now - driveSentAt >= DRIVE_REPEAT_MS)) {
    if (drivingHere()) session.flight.drive(c);
    else as2?.drive(c);
    driveSent = text;
    driveSentAt = now;
  }
}

function releaseDriveKeys() {
  if (!driveHeld.size) return;
  driveHeld.clear();
  sendDrive(true);
  renderDriveKeys();
}

function renderDriveKeys() {
  const box = $('drive-keys');
  box.style.visibility = driving() ? 'visible' : 'hidden';
  for (const k of box.querySelectorAll('[data-k]')) k.classList.toggle('down', driveHeld.has(k.dataset.k));
}

window.addEventListener('keydown', (e) => {
  if (!(e.code in DRIVE_KEYS) || e.ctrlKey || e.metaKey || e.altKey || !driving()) return;
  e.preventDefault();
  e.stopImmediatePropagation();
  if (driveHeld.has(e.code)) return; // key repeat
  driveHeld.add(e.code);
  sendDrive();
  renderDriveKeys();
}, true);
window.addEventListener('keyup', (e) => {
  if (!driveHeld.delete(e.code)) return;
  e.preventDefault();
  e.stopImmediatePropagation();
  sendDrive(true);
  renderDriveKeys();
}, true);
// A key let go while the window had no focus never sends its keyup: stop rather than fly on.
window.addEventListener('blur', releaseDriveKeys);
document.addEventListener('visibilitychange', () => { if (document.hidden) releaseDriveKeys(); });
setInterval(() => {
  if (!driving()) releaseDriveKeys();
  else if (driveHeld.size) sendDrive();
  renderDriveKeys();
}, DRIVE_REPEAT_MS / 2);

// ------------------------------------------------------------------ presentation & theme

function setPresent(on) {
  document.body.classList.toggle('present', on);
  $('btn-present-exit').hidden = !on;
  if (on) {
    selectTab('overview');
    document.documentElement.requestFullscreen?.().catch(() => {});
  } else if (document.fullscreenElement) {
    document.exitFullscreen?.().catch(() => {});
  }
}

document.addEventListener('fullscreenchange', () => {
  if (!document.fullscreenElement && document.body.classList.contains('present')) setPresent(false);
});

document.addEventListener('keydown', (e) => {
  const typing = ['INPUT', 'SELECT', 'TEXTAREA'].includes(document.activeElement?.tagName);
  if (e.key === 'Escape' && document.body.classList.contains('present')) setPresent(false);
  else if (!typing && !e.ctrlKey && !e.metaKey && !e.altKey && (e.key === 'p' || e.key === 'P')) {
    setPresent(!document.body.classList.contains('present'));
  }
});

function applyTheme(theme) {
  document.documentElement.dataset.theme = theme;
  try {
    localStorage.setItem(THEME_KEY, theme);
  } catch {
    // Not remembered.
  }
  overview.readTheme();
  reviewView?.draw();
  renderFleet();
}

// ------------------------------------------------------------------ effects guard
// The panels' glass blur costs frame time on machines that composite without a GPU
// (measured in software rendering: 50 ms frames with blur, 17 ms without; the radio
// loop was not affected). Time the first seconds of drawing and, if frames are slow,
// switch to the lite effects. ?fx=full or ?fx=lite overrides the choice.

function effectsGuard() {
  const forced = q.get('fx');
  if (forced === 'lite' || forced === 'full') {
    document.documentElement.dataset.fx = forced;
    return;
  }
  const frames = [];
  let last = 0;
  let start = 0;
  const tick = (t) => {
    if (!start) start = t;
    if (last) frames.push(t - last);
    last = t;
    if (t - start < 2500 || frames.length < 30) {
      requestAnimationFrame(tick);
      return;
    }
    frames.sort((a, b) => a - b);
    if (frames[Math.floor(frames.length / 2)] > 28) document.documentElement.dataset.fx = 'lite';
  };
  requestAnimationFrame(tick);
}

// ------------------------------------------------------------------ init

function init() {
  effectsGuard();
  if (!webusbOk && !bridgeUrl) $('browser-warning').hidden = false;
  const prefs = loadPrefs();
  if (prefs.uri) $('uri').value = prefs.uri;
  // Multi mode's remembered drones; ?mode=single|multi picks the mode (e.g. one link per lab session).
  fleetList = fromPrefs(prefs.fleet);
  const qm = ['single', 'multi'].includes(q.get('mode')) ? q.get('mode') : null;
  setMode(qm ?? prefs.mode ?? 'single', !qm);
  for (const b of document.querySelectorAll('#mode-switch [data-mode]')) b.addEventListener('click', () => setMode(b.dataset.mode));
  $('mode-switch').addEventListener('keydown', modeSwitchKeys);
  $('btn-fleet').addEventListener('click', openFleetPanel);
  $('btn-scan-connect').addEventListener('click', () => (scanSimulated ? onDemoFleet({ onlyTicked: true }) : onConnect()));
  $('btn-scan-config').addEventListener('click', () => showAs2Config(selectedOf(fleetList)));
  $('btn-fleet-config').addEventListener('click', () => showAs2Config(fleet ? fleet.members.map(({ name, uri }) => ({ name, uri })) : selectedOf(fleetList)));
  $('btn-as2-copy').addEventListener('click', copyAs2Config);
  // ?setup=flow|optitrack picks the flight setup (e.g. one link per lab session).
  applySetup(q.get('setup') ?? prefs.setup ?? DEFAULT_SETUP, !q.get('setup'));
  for (const b of document.querySelectorAll('#setup-switch [data-setup]')) {
    b.addEventListener('click', () => applySetup(b.dataset.setup));
  }
  $('setup-switch').addEventListener('keydown', setupSwitchKeys);
  // ?uri=radio://0/30/2M/E7E7E7E7E7 pre-fills the drone (one link per course drone).
  if (q.get('uri')) $('uri').value = q.get('uri');
  setUi('idle');
  $('conn-form').addEventListener('submit', onConnect);
  $('btn-demo').addEventListener('click', onDemo);
  $('btn-disconnect').addEventListener('click', onDisconnect);
  $('btn-scan').addEventListener('click', onScan);
  $('btn-scan-again').addEventListener('click', onScan);
  $('btn-scan-stop').addEventListener('click', () => { if (scanState) scanState.cancelled = true; });
  $('btn-scan-close').addEventListener('click', () => {
    if (scanState) scanState.cancelled = true;
    $('scan-panel').hidden = true;
  });
  $('scan-address').addEventListener('keydown', (e) => {
    if (e.key === 'Enter') {
      e.preventDefault();
      onScan();
    }
  });
  setScanUi(false);
  $('fd-height').replaceChildren(...FLIGHT.heights.map((h) => el('option', { value: String(h), selected: h === FLIGHT.defaultHeight }, `${h.toFixed(1)} m`)));
  $('btn-takeoff').addEventListener('click', onTakeoff);
  $('btn-land').addEventListener('click', onLand);
  $('btn-demoflight').addEventListener('click', onDemoFlight);
  if (realAs2) {
    bindAs2(realAs2);
    // Whatever the setup: the swarm monitor watches every Aerostack2 drone, Flow-deck ones too.
    realAs2.start();
  }
  $('btn-estop').addEventListener('click', () => onEstop('STOP'));
  $('btn-present').addEventListener('click', () => setPresent(true));
  $('btn-present-exit').addEventListener('click', () => setPresent(false));
  $('btn-theme').addEventListener('click', () => applyTheme(document.documentElement.dataset.theme === 'light' ? 'dark' : 'light'));
  navigator.usb?.addEventListener('disconnect', (e) => {
    if (session && session.device === e.device) {
      showError('The Crazyradio was unplugged.');
      teardown();
    }
    if (fleet && fleet.device === e.device) {
      showError('The Crazyradio was unplugged.');
      teardownFleet();
    }
  });
  window.addEventListener('pagehide', () => {
    session?.disconnect();
    fleet?.disconnect();
  });

  selectTab(q.get('tab') ?? prefs.tab ?? 'overview');
  if (q.get('present')) setPresent(true);

  // ?demo=<scenario>&run=1&guided=1 starts a demo automatically (screenshots, teaching).
  if (q.get('demo') && SCENARIOS[q.get('demo')]) {
    $('demo-scenario').value = q.get('demo');
    onDemo().then(() => {
      if (q.get('run') && session?.connected) {
        preflight.run();
        if (q.get('guided')) {
          preflight.startGuided('flow');
          preflight.startGuided('ranger');
        }
      }
    });
  }
}

init();

// For tests and the dev tools: read-only access to the live session.
Object.defineProperty(window, 'flightdeck', {
  value: { get session() { return session; }, get fleet() { return fleet; }, get fleetList() { return fleetList; }, get as2() { return as2; }, overview, tuning, params, preflight },
});

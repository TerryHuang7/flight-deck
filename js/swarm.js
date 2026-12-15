// The swarm monitor's logic: which drones, their colours, the closest pair. Pure (tested in
// tests/tests.js); the page shows it (js/ui/swarm-view.js, the 3D view), the Aerostack2 helper
// (dev/as2_helper.py) reports the drones: every /<name>/platform/info on the network.

export const SWARM = Object.freeze({
  warnM: 0.5, // closer than this: amber
  dangerM: 0.3, // closer than this: red (mission_swarm.py DRONE_COLLISION_RADIUS)
  poseStaleS: 1.0, // a pose older than this is not used: lost tracking, or Aerostack2 stopped
});

const AIRBORNE = new Set(['TAKING_OFF', 'FLYING', 'LANDING']);

// Categorical slots of the reference palette (dataviz), fixed order. Red is left out: it is
// STOP's colour, and a drone must never look like one.
const SLOTS = Object.freeze({
  dark: ['#338ced', '#e76624', '#00a888', '#d28e05', '#e24d8b', '#0aac23', '#9887ef'],
  light: ['#257de0', '#f47230', '#00b894', '#f2a600', '#ee7fac', '#008a17', '#6a4ce2'],
});

/** A drone keeps its colour: by the number its name ends with (drone3 -> slot 3), else by first sight. */
export class SwarmColors {
  constructor() {
    this.slots = new Map();
  }

  slot(name) {
    if (!this.slots.has(name)) {
      const m = /(\d+)$/.exec(name);
      this.slots.set(name, m ? Number(m[1]) : this.slots.size);
    }
    return this.slots.get(name) % SLOTS.dark.length;
  }

  color(name, theme = 'dark') {
    return (theme === 'light' ? SLOTS.light : SLOTS.dark)[this.slot(name)];
  }
}

export const isAirborne = (d) => AIRBORNE.has(d?.state);

/** Position (m) and yaw (degrees) of a drone's pose from the helper, or null. */
export function dronePose(d) {
  const p = d?.pose;
  if (!p || ![p.x, p.y, p.z].every(Number.isFinite)) return null;
  const yaw = Math.atan2(2 * (p.qw * p.qz + p.qx * p.qy), 1 - 2 * (p.qy * p.qy + p.qz * p.qz));
  return { pos: [p.x, p.y, p.z], yaw: (yaw * 180) / Math.PI };
}

const fresh = (d) => d.active && d.pose && Number.isFinite(d.poseAge) && d.poseAge <= SWARM.poseStaleS;

/**
 * The closest pair of drones in the air: {closest: {a, b, d, level} | null, trusted, reason}.
 * Distances between drones only mean something in one shared frame: OptiTrack, or the
 * simulator's true pose. Flow-deck drones each measure from where they started.
 */
export function separation(drones) {
  const up = (drones ?? []).filter((d) => fresh(d) && isAirborne(d));
  let closest = null;
  for (let i = 0; i < up.length; i++) {
    for (let j = i + 1; j < up.length; j++) {
      const a = up[i].pose;
      const b = up[j].pose;
      const d = Math.hypot(a.x - b.x, a.y - b.y, a.z - b.z);
      if (!closest || d < closest.d) closest = { a: up[i].name, b: up[j].name, d };
    }
  }
  if (closest) closest.level = closest.d < SWARM.dangerM ? 'danger' : closest.d < SWARM.warnM ? 'warn' : 'ok';
  const own = up.filter((d) => !['optitrack', 'sim'].includes(d.setup));
  const trusted = own.length === 0;
  const reason = trusted ? null
    : `${own.map((d) => d.name).join(', ')} ${own.length === 1 ? 'flies' : 'fly'} on ${own.length === 1 ? 'its' : 'their'} own estimate (Flow deck): the distances between drones are not known. Separation needs OptiTrack.`;
  return { closest, trusted, reason };
}

/**
 * Show the swarm monitor? With two or more drones whose Aerostack2 runs (or that went silent
 * in the air), or one flying that Flight Deck is not flying itself (a script started by hand).
 * @param {object|null} status the helper's status
 */
export function swarmMode(status) {
  // Silent but last heard in the air counts: lost mid-flight is when the monitor matters most.
  // Silent on the floor does not: that drone's Aerostack2 was just stopped.
  const relevant = (status?.swarm ?? []).filter((d) => d.active || isAirborne(d));
  if (relevant.length >= 2) return true;
  // Flight Deck's own swarm take-off (Multi mode): the swarm view, however many it flies.
  if (status?.swarmFlight && relevant.length) return true;
  const ownFlight = !!status?.phase && status.phase !== 'idle';
  return relevant.length === 1 && isAirborne(relevant[0]) && !ownFlight;
}

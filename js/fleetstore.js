// The fleet as Multi mode remembers it: which drones (by radio URI) are ticked, and the
// name each one goes by. Pure functions on plain data, so the page keeps it in its
// preferences and the tests check it directly.
//
// A name is the drone's Aerostack2 namespace (drone0, drone1...), so the scan list, the
// live fleet card, the config to paste and the in-flight swarm cards all use the same
// one. It must be a valid ROS name: letters, digits and underscores, not starting with a
// digit (rcl's namespace rules).

export const NAME_RE = /^[A-Za-z_][A-Za-z0-9_]{0,31}$/;

/** Every fleet entry: {uri, name, selected}. */
export const emptyFleet = () => [];

/** Same drone? URIs compared by channel, data rate and address, whatever their case. */
export const uriKey = (uri) => uri.trim().toUpperCase();

/** Why `name` cannot be used for the drone at `uri`, or null if it can. */
export function nameProblem(fleet, uri, name) {
  if (!NAME_RE.test(name)) {
    return 'A name is letters, digits and _ (up to 32), not starting with a digit: it becomes the Aerostack2 namespace, e.g. drone0.';
  }
  const other = fleet.find((e) => e.name === name && uriKey(e.uri) !== uriKey(uri));
  return other ? `${name} is already the name of ${other.uri}.` : null;
}

/** The first free droneN. */
export function nextName(fleet) {
  const taken = new Set(fleet.map((e) => e.name));
  for (let i = 0; ; i++) if (!taken.has(`drone${i}`)) return `drone${i}`;
}

export const entryFor = (fleet, uri) => fleet.find((e) => uriKey(e.uri) === uriKey(uri));

/** Tick or untick a drone. A drone ticked for the first time gets the next free name. Returns a new fleet. */
export function setSelected(fleet, uri, on) {
  const e = entryFor(fleet, uri);
  if (e) return fleet.map((x) => (x === e ? { ...x, selected: on } : x));
  return on ? [...fleet, { uri, name: nextName(fleet), selected: true }] : fleet;
}

/** Rename a drone. Throws with the reason when the name cannot be used. Returns a new fleet. */
export function rename(fleet, uri, name) {
  const why = nameProblem(fleet, uri, name);
  if (why) throw new Error(why);
  const e = entryFor(fleet, uri);
  return e ? fleet.map((x) => (x === e ? { ...x, name } : x)) : [...fleet, { uri, name, selected: false }];
}

/** The ticked drones, in the order they were first ticked: [{name, uri}]. */
export const selectedOf = (fleet) => fleet.filter((e) => e.selected).map(({ name, uri }) => ({ name, uri }));

/** Read back whatever the preferences held; anything malformed is dropped. */
export function fromPrefs(value) {
  if (!Array.isArray(value)) return emptyFleet();
  const out = [];
  for (const e of value) {
    if (!e || typeof e.uri !== 'string' || typeof e.name !== 'string' || !NAME_RE.test(e.name)) continue;
    if (entryFor(out, e.uri) || out.some((x) => x.name === e.name)) continue;
    out.push({ uri: e.uri, name: e.name, selected: !!e.selected });
  }
  return out;
}

/**
 * The drones' blocks for CW2's real-drone config (challenge_multi_drone
 * config_real/config/config.yaml), in that file's own form, and the launch line.
 * launch_as2.bash -c launches the real Crazyflie interface; -n picks these namespaces.
 * @param {{name: string, uri: string}[]} drones
 * @param {{setup?: string}} [opts] 'optitrack' adds each drone's rigid-body setting, commented
 */
export function as2Config(drones, { setup = 'flow' } = {}) {
  const names = drones.map((d) => d.name).join(',');
  const lines = [
    `# Flight Deck: ${drones.length} drone${drones.length === 1 ? '' : 's'} for challenge_multi_drone`,
    '# Replace the drone blocks at the end of config_real/config/config.yaml with these, then:',
    `#   ./launch_as2.bash -c -n ${names}`,
  ];
  if (setup === 'optitrack') {
    lines.push('# OptiTrack: also switch the settings at the top of that file to Motion Capture',
      '# (external_odom, plugin_name mocap_pose) and give each drone its rigid body below.');
  }
  for (const d of drones) {
    lines.push('', `${d.name}:`, '  platform:', '    ros__parameters:', `      uri: ${d.uri}`);
    if (setup === 'optitrack') {
      lines.push('  # state_estimator:', '  #   ros__parameters:', '  #     rigid_body_name: "?"  # its rigid body in Motive');
    }
  }
  return `${lines.join('\n')}\n`;
}

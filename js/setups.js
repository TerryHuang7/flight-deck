// The course's two flight setups. The page's checks, expected decks, hands-on
// checklist and overview notes follow the selected one.
//
// COURSE SETTINGS: edit these for your course. The values below come from the
// Brushless desk project (project_crazyflie_brushless/config/config.yaml and
// config_optitrack.yaml) and its launch scripts.

export const SETUPS = Object.freeze({
  flow: {
    id: 'flow',
    label: 'Flow deck',
    title: 'Flow deck · raw odometry',
    summary: 'The drone estimates its own position from the Flow deck (Kalman filter); Aerostack2 reads that estimate.',
    expectedDecks: ['bcFlow2'],
    as2: {
      config: 'config.yaml',
      namespace: 'cf_brushless',
      estimator: 'raw_odometry',
      externalOdom: false,
      start: './start_terminals.bash',
    },
    checklist: [
      'Flow deck fitted underneath, lens clean, before the drone was switched on (decks are detected at power-up)',
      'Flight area floor has texture and light (the flow sensor tracks the floor pattern)',
      'Drone placed at the mission\'s origin, facing its +x direction (raw odometry measures from where the drone\'s estimate started)',
      'This page disconnected before starting Aerostack2 (one Crazyradio, one program)',
    ],
  },
  optitrack: {
    id: 'optitrack',
    label: 'OptiTrack',
    title: 'OptiTrack · markers',
    summary: 'Motive tracks the markers; Aerostack2 reads the pose from the arena\'s OptiTrack stream and sends it to the drone.',
    expectedDecks: [],
    as2: {
      config: 'config_optitrack.yaml',
      namespace: 'crazy01',
      estimator: 'mocap_pose',
      externalOdom: true,
      start: './start_terminals.bash --optitrack',
      rigidBody: 'crazy01',
      // mission_autofly.py MAX_TILT_DEG: Aerostack2 takes its OptiTrack reference
      // from the first frame, tilt included.
      maxTiltDeg: 5,
    },
    checklist: [
      'Markers fitted firmly, none missing or dirty',
      'Motive shows a rigid body named exactly "crazy01", tracked (Aerostack2 silently uses a zero pose if the name is wrong)',
      'Rigid body made with the drone level and its front (+x, between M1 and M4) along Motive\'s +X',
      'Drone level on the floor when Aerostack2 starts (it takes its reference from the first OptiTrack frame)',
      'This page disconnected before starting Aerostack2 (one Crazyradio, one program)',
    ],
  },
});

export const DEFAULT_SETUP = 'flow';

export function setupById(id) {
  return SETUPS[id] ?? SETUPS[DEFAULT_SETUP];
}

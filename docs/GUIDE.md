# Flight Deck: full guide

[← Back to the overview](../README.md) · [Open Flight Deck](https://terryhuang7.github.io/flight-deck/)

A web page for students to check, understand, tune and hover-test a Crazyflie. It talks to the drone
through the student's own Crazyradio, directly from the browser (WebUSB), so it can be hosted as a plain
static site (GitHub Pages) with nothing to install.

| Tab | What it does |
|---|---|
| **Overview** | Live 3D view (attitude close up, or **Flight path**: the room, the drone at its estimated position and the path it flew; switches on by itself at take-off), battery, radio link, flight state, height, supervisor flags, roll/pitch, gyro and accelerometer charts, motor outputs, position trail, firmware, decks |
| **Preflight** | One-click diagnosis (link, firmware self-test, battery, supervisor, **decks on the board** read from each deck's identity memory, IMU at rest, changed gains), then **one test per deck found**: Flow deck (`flow_test.py` ported), Multi-ranger, Z-ranger, LED ring, AI deck processors; copy or download the report |
| **Tuning** | The PID cascade (position → velocity → attitude → rate) with every gain, its firmware default and its change; stage changes, write them, reset to defaults, export/import a tune file |
| **Parameters** | Every parameter in the firmware, searchable, with values; write access follows the safety policy |
| **Console** | The firmware's text output, with failure lines highlighted |
| **Help** | How the page talks to the drone, the safety model, setup and troubleshooting |

**Setup switch** (top bar): **Flow deck** (the drone flies on its own Flow-deck estimate; Aerostack2
`raw_odometry`, `config.yaml`) or **OptiTrack** (markers; Aerostack2 `mocap_pose`,
`config_optitrack.yaml`). It sets the decks the diagnosis requires, adds a setup check (Flow: deck fitted
and Kalman filter running; OptiTrack: drone level within the 5° Aerostack2's mission accepts), shows only
the hands-on tests that apply, adds the setup's checklist (things only a person can check, e.g. the rigid
body name in Motive), and changes what the overview says about position. The course-specific values
(namespaces, rigid-body name, launch commands, checklist items) are in `js/setups.js`.

**Scan** (next to Connect) finds the drones in range when the URI is unknown, e.g. after a previous team
changed it. Like cflib's scan it tunes every channel 0-125 and sends one empty (null) packet; a drone there
answers. It tries the default address `E7E7E7E7E7` at 2M, addresses that contain the channel (`…E756` on
channel 56), numbered addresses `…E701`-`…E710`, then the default at 1M and 250K, plus any address typed in
(about 1,700 probes, 5 s on a real Crazyradio 2.0). It sends nothing else, so it cannot command a drone. A
drone with any other address can only be found over USB (cfclient, Connect > Configure 2.x).

**Flight panel** (bottom right, every tab, also in presentation mode): **Take off** arms the drone, idles the
propellers for 1 s, climbs straight up to 0.5, 0.7 or 1.0 m and hovers until **Land** (straight
down, then disarm) or **STOP**. Take off asks for a second click. **STOP** is the emergency stop Aerostack2's
kill switch sends: motors off at once, drone locked until it is switched off and on. While the page flies the
drone, <kbd>Space</kbd> is STOP. Take off only works in the **Flow deck setup** (the drone must estimate its own
position; with OptiTrack the position comes through Aerostack2, which cannot run while the page holds the
radio) and only when the panel's checks pass: Flow deck seen, Kalman filter, battery at least 3.7 V at rest, not
on USB power, level within 5°, on the floor, supervisor ready to arm, telemetry arriving. It lands by itself on
low battery (firmware `pm.state` low power) or when telemetry stops for 1 s.

After touchdown, a drone that arms itself (2.x brushed) shows **Landed** for about 2.5 s while the page keeps sending
the stop setpoint. The firmware calls it "flying" for 2 s after the last thrust, so a page that went quiet would
trip its lost-link watchdog and lock the drone until a restart (`supervisor.c`). Disconnecting in that moment can
still lock it.

**Flight path** (button on the 3D view; on by itself at take-off): the camera zooms out to the room and
draws the drone (3× its size) at its position estimate, the path since take-off, its shadow on the floor and a
0.5 m grid. It records on every tab and stays after landing; **Clear path** starts again. It is the drone's own
estimate (`stateEstimate`, Flow deck): height comes from the downward range sensor, x/y from integrated optical
flow, which drifts with distance. In flight the controller steers the estimate onto the commanded path, so the
drawn path looks close to the plan even where the real drone wandered: the drift is exactly what it cannot show.
Only an outside measurement (OptiTrack) shows the real shape. Needs a Flow deck; nothing is drawn in the
OptiTrack setup, where the page has no position.

**OptiTrack take-off** (flight panel, OptiTrack setup, when run with `./start.sh` on the drone laptop): Take off
checks the drone (battery, level, ready to arm, not locked) and the arena's OptiTrack stream as the helper receives
it (`/optitrack/rigid_bodies` arriving, crazy01 in it, at least 30 frames/s as `mission_autofly.py` demands), so
away from the arena it says so at once instead of starting Aerostack2 for nothing. ROS 2 cannot find a network
joined after it started, so the helper restarts itself (about 10 s, never during a flight) when the laptop's
network changes, e.g. on joining the arena Wi-Fi. It then hands the Crazyradio to
Aerostack2 and asks the Aerostack2 helper (`dev/as2_helper.py`) to fly. The helper runs
`./start_terminals.bash --optitrack --watch=FILE`, waits until Aerostack2 reports crazy01 connected, then runs
`mission_autofly.py -n crazy01 --hold --height H` (H from the panel) itself: nothing is typed anywhere. Windows 1
and 2 are Aerostack2 and the ground station as usual; window 3 ("run by Flight Deck: nothing to type") shows the
script's output live and stops at "=== Flight over". If the script refuses to fly (its own preflight: OptiTrack,
battery, Aerostack2 state), the page says why in a banner once it has the Crazyradio back. **Land** sends that script one Ctrl+C (stop
and land), however often it is pressed: the script takes a second Ctrl+C as its kill switch, so it gets exactly one
per flight, and it runs in its own session, out of reach of a Ctrl+C typed in a terminal. **STOP** (or Space)
publishes Aerostack2's kill switch, which CW2's Crazyflie platform turns into the firmware's emergency stop (the
same packet as STOP in the Flow setup: motors off at once, the drone locked until it is power-cycled). The script
also lands by itself after 120 s. Ctrl+C in the `start.sh` terminal during a flight lands the drone and stops
Aerostack2 before exiting; Ctrl+C again cuts the motors, as in `mission_autofly.py`.
After the landing the helper stops Aerostack2 (`./stop_tmuxinator.bash crazy01`) and Flight Deck reconnects. The
3D view follows Aerostack2's pose meanwhile: the path drawn is OptiTrack's measurement. The helper runs nothing
but those scripts, lands the drone if the page goes away, and refuses to fly if `brushless_env.bash` reports the
wrong Crazyflie platform. In the **demo**, OptiTrack Take off never uses the helper (a simulated drone must not start the
real Aerostack2): the simulated drone climbs and hovers as Aerostack2 would fly it, and Land and STOP work as usual.
`python3 dev/as2_helper.py --simulate --port 8768` fakes Aerostack2 for testing the page: open
`?demo=brushless&setup=optitrack&as2=ws://127.0.0.1:8768` (the demo uses a helper only when `?as2=` names one
that says it is simulated; a page on the real drone refuses a simulated helper). Nothing starts, nothing flies.
`--sim-mocap none|nobody|slow` pretends a missing stream, a stream without crazy01 or 12 frames/s;
`--sim-refuse REASON` makes the mission refuse to fly.

**Keyboard driving, Flow deck setup** (brushed and Brushless): while the page's own flight hovers, the same keys as
below move the drone, with the same limits (`DRIVE` in `js/flight.js`): 0.3 m/s, 0.2 m/s up and down, 45°/s, within
1 m of where it first hovered and 0.3 to 1.0 m high, a key state older than 0.3 s counts as released. The position is
the drone's own estimate, so the fence drifts with it. No limit on the time driving: it lands on low battery. The
page's interlock and the USB bridge each refuse faster setpoints. Simulator-tested only.

**Keyboard driving, OptiTrack setup**: once the drone hovers and the script prints "Keyboard
driving on", W/S fly forward and back and A/D left and right in the drone's own directions, Q/E turn, R/F go up
and down; the keys light up on the 3D view and Space stays STOP. The page only reports which keys are down (on
every change and every 0.1 s while one is held); the helper passes them to `mission_autofly.py --drive` on its
stdin, and the script decides everything else: 0.3 m/s sideways, 0.2 m/s up and down, 45°/s turning, never more
than 1 m from the take-off point in x or y and 0.3 to 1.0 m above the floor (slowing to a stop at the fence), at
most 180 s of driving and 120 s without a key. A key state older than 0.3 s counts as released, so a page that
stops sending stops the drone; leaving the window releases every key; if stdin ends (the helper gone) the script
lands. A released key brakes and then holds the drone where it stopped, in the same speed mode: Aerostack2 takes
about a second to switch modes, so going back to its hover after every key left the next key dead for that long.
Land and STOP work as before.

**Multi mode** (top bar, *Single* / *Multi*): several drones live at once on one Crazyradio, before a swarm
flight. Press **Scan**, tick the drones, and name each one: the name is its Aerostack2 namespace (`drone0`,
`drone1`…, letters, digits and `_`, not starting with a digit), remembered by the page with the drones ticked.
**Connect** opens them one after another; the fleet card on the Overview then shows each drone's battery, power
and supervisor state, link quality and attitude (click a drone to follow it in the 3D view, click its name to
rename it). The dongle takes turns between the drones (`js/radioshare.js`, cflib's shared-radio method): it is
retuned to each drone's channel, data rate and address in turn, each drone keeping its own safelink bits, queue
and retry budget, and a drone with traffic (downloading its tables) gets up to 4 packets a turn. Each drone hears
from the page far more often than the 1 s after which the firmware drops its log blocks; one that stops answering
is marked lost and the others go on. **Identify** blinks a drone's six onboard LEDs for 4 s through `led.bitmask`
(firmware `drivers/src/led.c`: bit 7 overrides the LED sequencer), then writes back the value it had, so the
drone shows its usual status again. **Aerostack2 config…** gives the ticked drones as the per-drone blocks of
CW2's `config_real/config/config.yaml` (`uri:` under `platform`), with the launch line
`./launch_as2.bash -c -n drone0,drone1,…`; in the OptiTrack setup it adds each drone's `rigid_body_name` to fill
in. The page never flies the fleet over its own radio: each drone's flight interlock stays closed, so arming and
setpoints are refused before they reach the radio, and the only command it sends is the emergency stop (STOP on a
drone's row and STOP ALL, offered only when a drone reports itself armed or flying, since STOP locks a drone until
it is power-cycled). A browser can stall (0.7 s measured under load), and a Crazyflie without commands levels out
at 0.5 s and cuts its motors at 2 s: with several drones on one radio, one stall would drop them all.

**Take off all** (Multi mode, flight panel, two clicks like Take off) flies them through Aerostack2 instead, the way
the single OptiTrack take-off does. Flight Deck checks every drone first (connected, at least 3.7 V, able to arm,
not armed or flying; a Flow deck on each in the Flow deck setup; in the OptiTrack setup a rigid body named like
each drone, at 30 frames/s), then hands the Crazyradio over. The helper:
1. checks that the Crazyflie platform is CW2's patched one, writes an Aerostack2 config for exactly these drones
   (the brushless project's `config.yaml` or `config_optitrack.yaml` settings, flown on crazy01, plus each drone's
   `uri:` and, with OptiTrack, `rigid_body_name:` = its name), and starts Aerostack2 itself: the Crazyflie swarm
   platform (one process, every drone in the config) and per drone the state estimator, the speed controller and
   the motion behaviours, as the brushless tmuxinator template does, without its behaviour tree (it flies
   `trees/square.xml` on a `start` event). Each process has its own process group; config and output are kept in a
   `flightdeck_swarm_*` folder under the temp directory. Not through tmux and `~/.bashrc`, whose `ROS_DOMAIN_ID=0`
   would override the helper's own domain;
2. waits until Aerostack2 reports every drone connected (60 s at most, and says which did not);
3. runs `dev/swarm_hold.py`, `mission_autofly.py --hold` for several drones with its numbers: each drone connected,
   DISARMED and at least 3.7 V, and with a shared frame (OptiTrack, the simulator) every pair at least 0.5 m apart;
   arm and offboard each, climb together at 0.2 m/s, hover until Land all, STOP ALL, every drone down or 120 s; one
   Ctrl+C lands them all (a climb finishes first), a second is the kill switch for all; each drone disarmed at the
   end, never in the air. Flow-deck drones measure from where each started: stand them at least 1 m apart;
4. after the script, lands any drone still in the air with Aerostack2 before stopping it (never Aerostack2 stopped
   under a flying drone), stops its processes (Ctrl+C, then kill after 20 s), checks the platform let go of the
   radio, and the page reconnects the fleet.
The picture never drops to an empty stage: at the press the 3D view zooms out from the lineup into the room, each
drone waiting faint ("connecting") where it stood in the lineup until Aerostack2 reports it, then gliding to its
place; the flight panel follows the helper (Starting Aerostack2, connecting, preflight checks, with **Cancel** until
the climb: the script's one Ctrl+C, as for one drone; then the swarm; then Landed, Stopping Aerostack2). After the
landing the swarm stays on screen, as last reported, until the fleet is back on the radio; then the view zooms back
into the lineup, each drone gliding home from where it landed. In the air the page shows the swarm monitor below.
LAND ALL sends the script its one Ctrl+C; Land on a drone's card
lands only that one with Aerostack2 (the others keep hovering); STOP and STOP ALL are the kill switch. Closing the
page lands them (the script's Ctrl+C), and so does the helper dying (the script's stdin closes). While Aerostack2
has the radio, Connect, Demo and Scan refuse (the status pill says so). Every drone's flight is recorded for the
Review tab.

In the demo (Multi, then Demo), Take off all goes through the page's own simulated helper (`js/simhelper.js`): the
real helper's interface, phases and lines, `swarm_hold.py`'s numbers (0.2 m/s, 120 s, 0.5 m), the drones connecting
one by one, Land on one card, LAND ALL, STOP ALL, the radio handed back and the fleet reconnected, and each drone's
flight log for Review with Aerostack2's setpoint, as the real recorder writes it. So it shows a swarm flight as it
would look in the arena anywhere: no drones, no ROS, no helper running, a hosted page too. It never reaches a real
helper (it is not one), and it waits while the real swarm monitor shows drones in the air. In the OptiTrack setup
the drones stand at CW2's `world_swarm.yaml` places; in the Flow deck setup each measures from where it started, as
real Flow-deck drones do, so the swarm card says their distances are unknown. Preflight, Tuning, Parameters and Console work with one drone: in Multi mode each
has an *Open … alone* button. The 3D view shows every drone of the fleet side by side, each turning with its own
live attitude, on a ring in its card's colour (bolder for the one followed, flashing while it blinks); click one to
follow it. These are display places, not positions: over the radio the drones share no frame. In the demo, the
simulated room has seven drones (four swarm drones on channel 85, `E7E7E7E701`..`04`, the first three as in CW2's
`config_real`, with different batteries, and three others); Demo in Multi mode watches those four, ticking them if
they were not, plus any other drone of the room you ticked; Connect in the scan list connects exactly the ticked ones.

**Swarm monitor** (Overview, on the drone laptop): the Aerostack2 helper watches every Aerostack2 drone on the
network, found by its `/<name>/platform/info` topic (drone0..drone4, crazy01, any name), whoever flies it: a mission
script started by hand (`mission_swarm.py`) or Flight Deck. With two or more drones, or one flown by a script, the
Overview turns into the swarm view: every drone in the 3D view as the model, as one drone alone is drawn, at its
position, turning with its own attitude, propellers spinning in the air, over a ring in its own colour (by the number
in its name, never red; red when stopped), named, with its trail and a drop line to the floor (click a drone, or its
card, to follow it: its ring and axes stand out, the readouts are its own); one card per drone (state, battery, height, whether its pose still arrives, Land,
STOP); and the closest pair of drones in the air, joined in the 3D view, amber under 0.5 m and red under 0.3 m
(`mission_swarm.py`'s collision radius). It only warns. Distances between drones are trusted only in one shared
frame (OptiTrack, or the simulator): Flow-deck drones each measure from where they started, so there the monitor
says it cannot tell, and the 3D view draws them side by side, each from its own spot (in the order of the lineup,
or of their names), not all at the origin, and says so. Click a card to follow that drone (drawn as the model, its attitude in the readouts). The
flight panel becomes **LAND ALL** and **STOP ALL** (Space). STOP sends Aerostack2's kill switch to each drone at
once (the firmware's emergency stop: motors off, locked until power-cycled). Land cancels the drone's current move
and lands it with Aerostack2's own land behaviour, which disarms it on touchdown. If that disarm fails (an armed
Brushless idles its props), the helper disarms it, but only once Aerostack2 says it landed and it is within 0.15 m of
the floor it took off from: a Crazyflie's disarm turns its motors off wherever it is. A drone not down 40 s after
Land is left armed, and the helper says so. A drone still climbing is let finish first (cancelling a take-off sends
Aerostack2 to EMERGENCY).
LAND ALL first sends the script flying them one Ctrl+C (a script that names the drones, or whose name says mission or
swarm), so it stops sending moves; never a second one (a second Ctrl+C is `mission_autofly.py`'s kill switch). This
matters because `mission_swarm.py` lands only when someone answers its "Land? (y/n)" prompt, and a Ctrl+C at a
prompt leaves the drones hovering. Every drone's flight is recorded for the Review tab. The helper keeps listing a
drone that went silent in the air (its Aerostack2 stopped mid-flight), as lost.

**Flight review** (the Review tab, unlocked by the first flight that lands): after every flight, manual or
scripted, a 3D view of where it went (drag to turn it, scroll to zoom, double-click to go back; Top and Side
views too: a hover is a column in 3D and from the side, a dot from above), coloured by speed, height or (where it held
still at a setpoint) its distance from that setpoint, with its shadow on the floor (its footprint, from any side), a
height ruler at the take-off spot, the setpoints dashed, and markers for the take-off, the landing or STOP, the
fastest point and the point furthest off, each with a line down to the floor; a height strip (hover either to see the values at that moment); eight numbers (flight time to
touchdown, distance flown, maximum height and speed, how still it held, setpoint or height error, battery,
touchdown speed); and three to five findings with the reason when something is off (drift while climbing, measured
from where it sat on the floor and named in the drone's own directions; wandering while asked to hold; a hard
landing; a motor at full thrust or working harder than the others; a low battery; STOP). A swarm is one entry in
the flight list (*swarm of 4: drone0, …*): the logs flown together (in the air at the same time, one per drone, in
one setup; the logs themselves stay one per drone, so a script's swarm is found the same way). Every drone's path is
in the same view; one chip per drone chooses which one is shown in colour, with its markers, numbers, findings and
height strip, while the others stay faint in their swarm colours (named; a click on a faint path chooses that
drone too); **Others** hides them. Flow-deck swarms are drawn side by side, each from its own start. Two recorders write the
same log (`js/review.js` describes it): the page records the flights it sees over the radio (the Flow-deck setup and
the demo; the path is then the drone's own estimate, which the review says), and the Aerostack2 helper records every
armed Aerostack2 flight of crazy01 or cf_brushless, whoever flies it: Flight Deck's take-off and keyboard driving
or a mission script started by hand (it names the script it finds). The helper keeps 3 s from before the arming,
saves each flight to `flights/` (never published: `.gitignore`) and sends it to the page; the review lists earlier
flights too. Download log saves the JSON; Open log reads one back. The measures only claim what the log can show:
"held within" needs a stretch of at least 3 s when the drone was told to keep still (keys up, a setpoint that did
not move, Flight Deck's hover), and the setpoint error is measured only while holding at a setpoint, because
Aerostack2's take-off and go-to send their goal as the setpoint, not a path.

**Demo flight** (flight panel, demo mode only): the simulated drone takes off and flies the route of
`mission_autofly.py` (0.7 m up, forward 0.5 m, up 0.2 m, a full clockwise circle of radius 0.5 m facing along the
path, down, back, land) by itself, like an onboard trajectory, to show the flight path view. The page sends it
no movement commands, so the real-flight rules are unchanged. Land and STOP work during it.

**Flow deck state** (Preflight, Take off, Overview; `flowDeckState` in `js/diagnostics.js`): instead of only
"detected" or not, the page combines the deck's ID chip, the laser's flag (`deck.bcZRanger2`) and the floor
camera's flag (`deck.bcFlow2`), which `flowdeck_v1v2.c` sets separately:

| What Preflight says | What the drone reported |
|---|---|
| No Flow deck detected: no signal | no ID chip: not fitted, no contact, or fitted after power-up |
| Detected, but its ID chip is unreadable | a chip answers with damaged data (usually poor contact) |
| Detected, but the floor camera is not working | ID chip and laser answer, camera does not |
| Detected, but the height sensor is not working | ID chip and camera answer, laser does not |
| Detected, but neither sensor answers | only the ID chip answers |
| Detected, but the drone started no decks | another deck is unreadable or conflicts (`deck_info.c`) |
| Not checked: the radio could not read its state | a failed read, shown as a warning, not as a missing deck |

Take off needs both sensors started. These states are tested on the simulated drone only.

**Decks on the board** (Preflight): every Crazyflie deck carries a small 1-wire memory with its identity
(firmware `docs/functional-areas/deck_memory_format.md`): VID/PID, board name, revision, and which expansion-port
pins it drives low and high. The page reads them all and checks each one's checksums. Per deck it reports the
name, revision, driven pins, and whether this firmware's driver started it (`deck.<name>`). It fails a deck whose
memory does not read back (badly seated), two decks driving the same pin when one drives it high, and the
firmware's own power-up error "Driver Gpio usage conflicts with a previously enumerated deck driver", after which
the firmware starts no deck at all (`deck_info.c`). A deck the firmware has no driver for shows as a warning.
Found while building it: the format document's LED-ring example prints header checksum 0x44, but the firmware's
own check (CRC32[0] of 7 bytes, `deck_core.h`, `crc32.c`) gives 0xB1 for those bytes; the key/value checksum is right.

**Deck tests** (Preflight, one per deck found):
- **Flow deck v2**: `flow_test.py` ported, same steps and limits. Hold the drone level about 35 cm up and still:
  camera surface quality (`motion.squal`) above 0 in at least 80 % of samples, height 15-70 cm, estimate drift
  under 10 cm in 4 s. Then 50 cm forward measured as 30-70 cm, and 30 cm left as 15-45 cm, each within 20 cm across.
  It also reports the camera's exposure and brightest pixel.
- **Multi-ranger**: a hand about 5 cm from each of the 5 sensors.
- **Z-ranger** (without a Flow deck): the range follows a lift.
- **LED ring**: runs the firmware's own LED test (`ring.effect` 8, `ledTestEffect`) for 6 s: all 12 LEDs red,
  green and blue in turn, headlights blinking. You say what you saw, then the old effect goes back.
- **AI deck**: automatic. Reads whether its ESP32 and GAP8 started their firmware or sit in their bootloader
  (deck memory, `deck_memory.c`), plus its Wi-Fi line from the console.
Other decks are listed as found, with no test. The barometer check is gone: it said nothing a student could act on.

**Presentation mode** (button or <kbd>P</kbd>) shows the live overview full screen for a projector.
**Demo** runs the whole page against a simulated drone (healthy Brushless, healthy brushed, or a faulty
one), so it works in any browser and without hardware.

## Safety model

The page takes off, hovers, moves slowly by the keyboard while hovering, and lands, and can always stop the motors.
It never sends a high-level command, an external position, or a motor test. Enforced in code, not
by convention (`js/safety.js`, `js/flight.js`, tested in `tests/`):

1. **Packet interlock.** Every outgoing packet passes `assertPacketAllowed()`. TOC queries, log-block
   setup, parameter reads/writes by id, default-value queries and the platform version queries get
   through. Of the flight packets, only four:
   - **emergency stop** (localization port, type 3), **disarm** and the **stop setpoint** (zero thrust), at
     any time: they can only stop motors;
   - **arm** and **hover setpoints** at 0 to 1 m, and only while a flight started by Take off is open. They may
     move the drone only while it hovers (keyboard driving), at most 0.3 m/s and 45°/s and from 0.3 m up.

   Memory: the list of memories and reads of at most 24 bytes (each deck's identity memory, the deck memory);
   never a memory write (the EEPROM holds the radio settings).

   The old commander port, every other generic setpoint, the high-level commander, every other localization
   packet (external pose, and the emergency-stop *watchdog*, which would lock the drone 1 s after any later
   silence, until reboot), memory, supervisor and other platform commands are refused before they reach the radio.
2. **How it flies** (`js/flight.js`). Hover setpoints are streamed at 20 Hz from the radio loop, like cflib's
   MotionCommander, not handed to the onboard high-level commander. If the page stops (tab closed, laptop
   asleep, dongle pulled), the firmware levels the drone after 0.5 s without a setpoint and cuts its motors at
   2 s (`supervisor.c`, `COMMANDER_WDT_TIMEOUT_STABILIZE`/`_SHUTDOWN`); the high-level commander renews its
   own setpoint every cycle (`stabilizer.c`), so a drone flown by it would keep hovering with nobody in
   control. Disconnecting during a flight sends STOP first. Nothing on the page may block it (no `confirm()`
   while flying), because a blocked page stops the setpoints.
3. **Parameter policy.** `paramWriteRule()` allows controller gains (`pid_rate`, `pid_attitude`,
   `velCtlPid`, `posCtlPid`, Mellinger/INDI/Lee/Brescianini gains) for everyone. Other parameters need
   **instructor mode** (a toggle on the Parameters tab). **Locked for everyone, in every mode**:
   `motorPowerSet.*` (drives motors directly), `health.*` (propeller/battery tests), `powerDist.*`
   (idle thrust), `supervisor.*` and `stabilizer.stop` (safety supervisor), `pm.*` (battery limits),
   hardware-test and system groups. Each lock cites its firmware source. No writes during a flight.
   Two harmless settings the deck tests change are open to everyone: `kalman.resetEstimation` (restarts the
   position estimate, as `flow_test.py` and cflib's MotionCommander do) and `ring.effect` (the LED test pattern).
4. **Bounds.** Students can set gains between 0 and 3× the firmware default (D and FF terms with a zero
   default: up to the same axis's P), thrust base ±25 %; out-of-range values are refused. Instructor mode
   lifts these bounds, never the locks.
5. **Volatile only.** Nothing is written to the drone's EEPROM. Switching the drone off restores every
   default. Writes are refused while the drone reports it is flying.
6. Every write is **confirmed**: the firmware echoes the packet back after applying it
   (`param_logic.c`), and the page checks the echoed bytes.

What STOP does, from the firmware (2024.10.2): the stop is latched; from every armed or flying state the
supervisor goes through "exception: free fall" to **Locked**, which nothing but a reboot leaves
(`supervisor_state_machine.c`). In the supervisor's Landed state (just after touchdown, propellers idling)
the stop only applies once the drone disarms or 3 s later (`LANDING_TIMEOUT_MS`), so STOP also sends a disarm.
On the Brushless the propellers spin at idle whenever it is armed (`CONFIG_MOTORS_DEFAULT_IDLE_THRUST 7000`).

Aerostack2's Crazyflie platform writes `stabilizer.controller`, `stabilizer.estimator`,
`locSrv.extQuatStdDev` and the LED ring when it connects, and never the PID gains, so a tune made here is
what the drone flies with in a mission until it is switched off. The Preflight report lists every gain
that differs from the firmware default.

## Requirements for students

- **Chrome or Edge** on a desktop. Firefox and Safari have no WebUSB (the demo still works).
- **Linux:** the Bitcraze udev rule (in the Help tab). Chromium from a snap also needs
  `sudo snap connect chromium:raw-usb`.
- **Windows:** WinUSB driver on the Crazyradio via Zadig (the same step as for cfclient).
- cfclient, Aerostack2 and cflib scripts closed: one dongle, one program.

## Hosting (GitHub Pages)

Plain HTML/CSS/ES modules, no build step.

1. Push this folder to a GitHub repository (or to a `docs/` folder of one).
2. Repository → Settings → Pages → Deploy from a branch → pick the branch and folder.
3. Share `https://<org>.github.io/<repo>/`. WebUSB needs HTTPS, which Pages provides.

`.nojekyll` stops GitHub's Jekyll step from touching the files. `dev/` holds development tools only and
can be left out of the published copy.

## Running locally

```bash
./start.sh          # web server + USB bridge (for Firefox), opens the page; Ctrl+C stops both
./start.sh demo     # the simulated drone only
# or by hand: python3 dev/serve.py, then open http://127.0.0.1:8765/ (localhost counts as a secure context for WebUSB)
```

Opening `index.html` as a file is not enough: Firefox runs the demo that way, but the bridge only accepts pages
from `http://127.0.0.1:8765`, and Chrome does not load the page's scripts from a file.

`dev/serve.py` is `python3 -m http.server` bound to 127.0.0.1 that also sends `Cache-Control: no-cache`, so
the browser checks for a newer file every time. With the plain server, Firefox keeps running cached scripts
for hours after they change; a browser in that state can open `http://127.0.0.1:8765/fresh/` (same files,
URLs it has never cached).

URL options: `?setup=flow|optitrack` picks the setup, `&uri=radio://0/30/2M/E7E7E7E7E7` fills in the
drone, `&demo=brushless|brushed|faulty` starts a demo (matched to the setup), `&run=1` runs the
diagnosis, `&guided=1` the hands-on tests, `&tab=tuning` opens a tab, `&present=1` presentation mode.
Handy for one link per course drone and setup.

## Tests

`tests/` runs the protocol primitives, the safety policy, the tuning model, and full sessions against
the simulated Crazyradio and Crazyflie: clean link, 15 % uplink and 15 % ACK loss, firmware without
safelink, a faulty drone, parameter writes, refused writes and packets, defaults on old firmware. Multi mode:
one dongle serving three simulated drones (each answering as itself, safelink per drone, no packet handled
twice), a fleet with a drone that is not there and one switched off mid-way, Identify's LED writes and their
undo, STOP reaching only the drone named, no arming or setpoint ever sent, and the names and config text.

Open `http://127.0.0.1:8765/tests/` in any browser; the title becomes `PASS n/n` or `FAIL k/n`.
`?only=<text>` runs the tests whose name contains the text. Headless, from a terminal (Firefox):

```bash
python3 dev/browser.py --tests          # exit code 0 only if every test passes
python3 dev/browser.py tests/ui/swarm_handover.json   # the demo's Take off all, sampled every 50 ms: never an
                                        # empty stage, all four drones in the swarm view, the flight panel's steps
python3 tests/test_as2_helper.py        # the Aerostack2 helper's Land, STOP and Ctrl+C paths (no ROS needed)
python3 tests/test_flight_recorder.py   # the helper's flight recorder, fed synthetic Aerostack2 messages
python3 tests/test_swarm_helper.py      # which scripts LAND ALL and STOP ALL interrupt, and how often
```

`tests/test_as2_helper.py` runs the real helper against a stand-in project folder whose `mission_autofly.py`
keeps the real script's Ctrl+C rules. It checks that the script gets exactly one Ctrl+C whether Land is pressed
once or three times, the tab is closed, STOP is pressed or Ctrl+C reaches the helper's terminal (twice: the kill
switch), that a cancel during the script's start-up is not lost, that "NOT CW2" stops the script before it starts,
and that a refusal by the script (its "NOT FLYING: ...", exit 0) is reported as not taken off, with its reason,
in the status and in window 3's log; that keys reach the script only while driving is on; and that a network change
restarts an idle helper but never one in flight.

Keyboard driving is also tested against Aerostack2's multirotor simulator, on ROS domain 42 so that it never meets
the real crazy01 (needs ROS 2 and CW2's install):

```bash
python3 tests/test_mission_drive.py      # the script's speeds, fence, hold and key reader (ROS sourced)
tests/sim_drive/up.sh                     # simulated crazy01 with the Crazyflie platform's control modes
python3 tests/sim_drive/drive_test.py    # (ROS_DOMAIN_ID=42) forward, turn, fence, ceiling, dead page, helper gone, Land
tests/sim_drive/e2e.sh                    # the real helper + mission_autofly.py --drive, keys from a scripted page
tests/sim_drive/down.sh
tests/sim_swarm/up.sh                     # three simulated drones (CW2's world_swarm.yaml), domain 42
tests/sim_swarm/e2e.sh                    # the swarm monitor: STOP one, LAND ALL against a script that keeps sending moves
tests/sim_drive/down.sh
tests/sim_swarm/takeoff_e2e.sh            # Take off all: the helper starts Aerostack2 for four drones itself (--swarm-sim)
tests/sim_drive/down.sh
```

`takeoff_e2e.sh` runs the real helper with `--swarm-sim` (refused unless ROS_DOMAIN_ID is 42: Aerostack2's
multirotor simulator in place of the Crazyflie platform, CW2's `world_swarm.yaml` places) and `battery.py` (the
simulator publishes no battery). The page asks for four drones at 0.5 m; they hover; Land on drone2's card lands
only drone2; LAND ALL lands the others; the helper stops Aerostack2 and frees the radio; four flights are recorded;
no Aerostack2 process is left on domain 42.

The swarm test flies `tests/sim_swarm/swarm_script.py`, which re-sends a waypoint to every drone every 0.5 s and, on
Ctrl+C, stops without landing (`mission_swarm.py` at its Land prompt): STOP stops only the drone it names, LAND ALL
interrupts the script once and lands the others, which Aerostack2's landing disarms (it rejects the script's moves
once they are down), and every flight is recorded with the script's name.

The simulator is written from the same documentation and firmware source as the client. Passing tests
show the client is self-consistent and robust to loss and duplication. They do not replace a test against
real hardware (below).

## Testing against a real drone without Chrome (`dev/`)

`dev/usb_bridge.py` lets the page use a real Crazyradio from any browser: `dev/bridge-device.js`
implements the WebUSB calls the page makes and forwards them over a local WebSocket to the bridge,
which performs them with pyusb (as cflib does). Everything above the USB transfers is the page's real code.

```bash
python3 dev/usb_bridge.py                     # needs pyusb and websockets; listens on 127.0.0.1:8766
python3 dev/serve.py
# http://127.0.0.1:8765/?bridge=ws://127.0.0.1:8766            the full page on the real drone
# http://127.0.0.1:8765/dev/hardware.html?uri=radio://0/30/2M/E7E7E7E7E7&write=1   scripted check
```

The bridge has its own interlock (of the packets that can move a motor it passes only arm/disarm, the stop
setpoint, hover-in-place setpoints up to 1 m and the emergency stop; it refuses the old commander, other
setpoints, the high-level commander, other localization packets, memory, supervisor and other platform
commands, and EEPROM parameter commands), only binds to 127.0.0.1, and
only accepts pages from `--origin` (default `http://127.0.0.1:8765`), because browsers let any website
open a WebSocket to localhost.

## Code map

| File | Role |
|---|---|
| `js/crazyradio.js` | WebUSB driver for the Crazyradio PA / 2.0 (port of cflib `crazyradio.py`) |
| `js/radiolink.js` | Continuous polling link with safelink (port of cflib `radiodriver.py`) |
| `js/crtp.js` | CRTP constants, encoding, URI parsing |
| `js/crazyflie.js` | Platform info, TOC download and cache, parameter read/write/defaults, log blocks, console |
| `js/safety.js` | Packet interlock and parameter write policy |
| `js/decks.js` | Deck identity memories (1-wire) and the deck memory: parsing, pins, conflicts |
| `js/decktests.js` | One functional test per deck (Flow deck, Multi-ranger, Z-ranger, LED ring, AI deck) |
| `js/flight.js` | Take off / hover / land / STOP: the take-off checks and the state machine the radio loop runs |
| `js/review.js` | Flight review: the log format and the analysis (phases, distance, hold, drift, setpoint error, findings), and which logs were flown together (a swarm) |
| `js/swarm.js` | Swarm monitor: when it shows, each drone's colour, the closest pair and whether distances can be trusted |
| `js/ui/swarm-view.js` | The swarm card: a row per drone with Land and STOP, the closest pair |
| `js/flightlog.js` | Records the page's own flights (Flow deck, demo) as flight logs |
| `js/ui/review-view.js` | The Review tab: the 3D trajectory (turn, zoom, Top and Side; a swarm's drones together, one chosen), height strip, numbers, findings |
| `js/as2link.js` | Link to the Aerostack2 helper: OptiTrack take-off, land, kill switch, Aerostack2's state and pose |
| `dev/as2_helper.py` | The Aerostack2 helper (runs on the drone laptop; `start.sh` starts it) |
| `start.sh` | Starts the web server, the USB bridge and the Aerostack2 helper, and opens the page |
| `js/session.js` | One connection: everything above, as events, without DOM |
| `js/diagnostics.js` | Checks and thresholds (calibrate `THRESHOLDS` on a known-good drone) |
| `js/tuning.js` | PID cascade definition, bounds, tune files |
| `js/setups.js` | The course's two flight setups (edit for your course) |
| `js/scanner.js` | Finds drones in range: channels, data rates, address conventions |
| `js/radioshare.js` | Multi mode: one Crazyradio taking turns between several drones, each link with RadioLink's rules |
| `js/fleet.js` | Multi mode: each drone's connection, telemetry and state, Identify (LEDs), STOP; no DOM |
| `dev/swarm_hold.py` | Take off all: the drones climb together, hover until Land all, land together (run by the helper) |
| `js/simhelper.js` | The demo's Aerostack2 helper, in the page: Take off all played on simulated drones, as the real one flies it |
| `js/fleetstore.js` | Multi mode: ticked drones and their names (Aerostack2 namespaces), the config text for CW2 |
| `js/ui/fleet-view.js` | The fleet card: a row per drone with its state, battery, link, attitude, Identify and STOP |
| `js/ui/scan-view.js` | The scan list in both modes: pick one (Single), tick and name several (Multi) |
| `js/sim.js` | Simulated Crazyradio + Crazyflie (demo and tests) |
| `js/ui/*.js`, `js/app.js` | Views and page controller |
| `css/style.css` | All styling: colour tokens (dark and light theme), layout, motion |
| `fonts/` | Barlow and Barlow Semi Condensed, bundled so nothing is fetched from a font service (SIL Open Font License, `fonts/OFL.txt`) |

## Protocol sources

Wire-level constants come from cflib 0.1.34 (`crazyradio.py`, `radiodriver.py`, `crtpstack.py`,
`log.py`, `param.py`, `toc.py`, `platformservice.py`) and crazyflie-firmware master (`param_logic.c`,
`param.h`, `console.c`, `supervisor.c`, `platformservice.c`, `motors.c`, `health.c`, the controller
sources and `platform_defaults_*.h`), plus the Bitcraze CRTP documentation.

## Staying connected

The page polls the radio continuously, paced only by the USB transfers: no timers in the radio loop.
Browsers hold back timers in background tabs, and the drone deletes its log blocks after 1 s without a
packet (`log.c`, `RADIO_ACTIVITY_TIMEOUT_MS`), so a timed pause there made the page freeze after a window
switch. If telemetry stops anyway, the page sets it up again; if radio traffic stops for 3 s, it reconnects
on its own. The Radio link tile shows the telemetry delay, measured from the drone's own timestamps.

## Known limits

- Thresholds in `js/diagnostics.js` have not been calibrated on a reference drone; treat verdicts as
  guidance.
- Motors are not tested one at a time: that is cfclient's job, with an instructor.
- Take off has been tested against the simulator (`tests/`), whose supervisor model follows the firmware
  source, and its packets against the bridge's interlock. Not yet flown on a real drone: crazy01 had no
  Flow deck when this was written.
- One dongle, one program: the page cannot run while Aerostack2 or cfclient holds the Crazyradio, so
  tuning happens on the ground, before the mission.
- Take off all has flown in Aerostack2's simulator only (four drones, `tests/sim_swarm/takeoff_e2e.sh`), not on
  real drones: the Crazyflie swarm platform with several drones on one radio, the OptiTrack rigid-body names, and
  real take-off spacing still need a first real flight, with the drones well apart.
- Multi mode has been tested against the simulated room only. On a real radio each drone gets a share of the
  dongle's packets, so connecting takes longer than in the demo (3.3 s for three drones the first time, 0.8 s
  with the parameter tables cached), and Identify's `led.bitmask` has not been checked on a real drone yet.

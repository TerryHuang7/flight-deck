#!/bin/bash
# The whole OptiTrack chain against the simulator (start ./up.sh first): Flight Deck's real helper,
# the real mission_autofly.py --drive, keys from page.py. The project folder is a stand-in whose
# start/stop scripts do nothing (the simulator runs already) and whose env file selects domain 42.
set -u
HERE="$(cd "$(dirname "$0")" && pwd)"
ROOT="$(cd "$HERE/../.." && pwd)"
BRUSHLESS=${BRUSHLESS_DIR:-/home/drone/project_gazebo_ws/src/project_crazyflie_brushless}
CW2=${CW2:-/home/drone/challenge_multi_drone_cw}
P=$(mktemp -d); trap 'kill $H 2>/dev/null; rm -rf "$P"' EXIT
ln -s "$BRUSHLESS/mission_autofly.py" "$P/mission_autofly.py"
printf '#!/bin/bash\necho "start_terminals.bash $* (e2e: the simulator runs already)"\n' > "$P/start_terminals.bash"
printf '#!/bin/bash\necho "stop_tmuxinator.bash $* (e2e: the simulator is kept)"\n' > "$P/stop_tmuxinator.bash"
chmod +x "$P"/*.bash
printf 'set +u\nsource /opt/ros/humble/setup.bash\nsource %s/install/setup.bash 2>/dev/null\nexport ROS_DOMAIN_ID=42\n' "$CW2" > "$P/brushless_env.bash"
set +u; source /opt/ros/humble/setup.bash; source "$CW2/install/setup.bash" 2>/dev/null; set -u
export ROS_DOMAIN_ID=42
PORT=8775
XDG_RUNTIME_DIR="$P" python3 "$ROOT/dev/as2_helper.py" --port $PORT --origin http://127.0.0.1:8765 --project "$P" \
  --flights "$P/flights" > "$P/helper.out" 2>&1 &
H=$!
for _ in $(seq 50); do ss -ltn "sport = :$PORT" | grep -q LISTEN && break; sleep 0.2; done
python3 "$HERE/page.py" $PORT
echo "--- helper:"; grep -E 'keys:|landed|aborted|idle' "$P/helper.out"
echo "--- window 3 (last line):"; tail -1 "$P/flight_deck_mission.log"
echo "--- flight review: the recorded flight"
for f in "$P"/flights/*.json; do
  python3 - "$f" <<'PY'
import json, sys
log = json.load(open(sys.argv[1]))
print(f"{log['id']}: {len(log['pose']['t'])} poses over {log['pose']['t'][-1]:.1f} s, setpoints {len(log.get('ref', {}).get('t', []))}, "
      f"target {log.get('target')}, fence {log.get('fence')}")
print('events:', ', '.join(f"{e['kind']}{'(' + e['text'][:20] + ')' if e.get('text') else ''}@{e['t']:.1f}" for e in log['events']))
PY
  cp "$f" "${KEEP_LOG:-/dev/null}" 2>/dev/null || true
done

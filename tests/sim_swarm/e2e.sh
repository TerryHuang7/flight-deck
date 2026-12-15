#!/bin/bash
# The swarm monitor against the simulator (start ./up.sh first): Flight Deck's real helper,
# a swarm script that keeps sending moves (swarm_script.py), and check.py as the page.
set -u
HERE="$(cd "$(dirname "$0")" && pwd)"
ROOT="$(cd "$HERE/../.." && pwd)"
CW2=${CW2:-/home/drone/challenge_multi_drone_cw}
P=$(mktemp -d)
set +u; source /opt/ros/humble/setup.bash; source "$CW2/install/setup.bash" 2>/dev/null; set -u
export ROS_DOMAIN_ID=42
PORT=8777
python3 "$ROOT/dev/as2_helper.py" --port $PORT --origin http://127.0.0.1:8765 --project "$P" --flights "$P/flights" > "$P/helper.out" 2>&1 &
H=$!
python3 "$HERE/swarm_script.py" > "$P/script.out" 2>&1 &
S=$!
for _ in $(seq 50); do ss -ltn "sport = :$PORT" | grep -q LISTEN && break; sleep 0.2; done
python3 "$HERE/check.py" $PORT
RC=$?
for _ in $(seq 50); do kill -0 $S 2>/dev/null || break; sleep 0.1; done
if kill -0 $S 2>/dev/null; then
  echo "FAIL LAND ALL's Ctrl+C: the swarm script is still running"; RC=1
else
  echo "PASS LAND ALL's Ctrl+C: the swarm script stopped sending moves and ended ($(grep -c 'interrupted' "$P/script.out") interrupt message)"
fi
grep -q 'script: swarm_script.py' "$P"/flights/*.json && echo "PASS the recordings name the script that flew" \
  || { echo "FAIL the recordings do not name the script"; RC=1; }
N=$(grep -c -E 'drone[01]: landed and disarmed' "$P/helper.out")
[ "$N" -eq 2 ] && echo "PASS the helper saw drone0 and drone1 land and disarm (by Aerostack2's land behaviour)" \
  || { echo "FAIL the helper did not see drone0 and drone1 land and disarm ($N of 2)"; RC=1; }
echo "--- the helper:"; grep -E 'found|STOP|Land|landed|Ctrl\+C|flight recorded' "$P/helper.out"
kill -9 $S 2>/dev/null  # rclpy catches SIGTERM: a test script would keep running
kill $H 2>/dev/null; wait 2>/dev/null; rm -rf "$P"
exit $RC

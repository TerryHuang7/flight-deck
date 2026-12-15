#!/bin/bash
# Multi mode's swarm take-off against Aerostack2's simulator, on ROS domain 42 only: the real
# helper (--swarm-sim: the multirotor simulator in place of the Crazyflie platform) starts
# Aerostack2 for four drones itself, dev/swarm_hold.py flies them, takeoff_check.py is the page.
# Nothing to start first. ../sim_drive/down.sh clears anything left on domain 42.
set -u
HERE="$(cd "$(dirname "$0")" && pwd)"
ROOT="$(cd "$HERE/../.." && pwd)"
CW2=${CW2:-/home/drone/challenge_multi_drone_cw}
P=$(mktemp -d)
set +u; source /opt/ros/humble/setup.bash; source "$CW2/install/setup.bash" 2>/dev/null; set -u
export ROS_DOMAIN_ID=42
PORT=8778
python3 "$HERE/battery.py" drone0 drone1 drone2 drone3 > "$P/battery.out" 2>&1 &
B=$!
python3 "$ROOT/dev/as2_helper.py" --port $PORT --origin http://127.0.0.1:8765 --project "$P" --flights "$P/flights" --swarm-sim > "$P/helper.out" 2>&1 &
H=$!
for _ in $(seq 50); do ss -ltn "sport = :$PORT" | grep -q LISTEN && break; sleep 0.2; done
python3 "$HERE/takeoff_check.py" $PORT
RC=$?
left=$(for p in $(pgrep -f 'ros2 launch|/lib/as2_' 2>/dev/null); do tr '\0' '\n' < /proc/$p/environ 2>/dev/null | grep -qx 'ROS_DOMAIN_ID=42' && echo $p; done | wc -l)
if [ "$left" -eq 0 ]; then echo "PASS no Aerostack2 process left on domain 42"; else echo "FAIL $left Aerostack2 processes left on domain 42"; RC=1; fi
echo "--- the helper:"; grep -E 'Aerostack2 started|swarm|Land|STOP|Ctrl\+C|landed|stopping|idle|flight recorded|NOT' "$P/helper.out" | cut -c1-170 | head -24
kill $H 2>/dev/null; kill $B 2>/dev/null; wait 2>/dev/null; rm -rf "$P"
exit $RC

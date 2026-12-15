#!/usr/bin/env bash
# Start Flight Deck on this computer and open it in the browser.
#
#   ./start.sh          the real drone: web server + USB bridge + Aerostack2 helper
#   ./start.sh demo     the simulated drones only (no Crazyradio needed)
#
# Leave this terminal open while you use the page. Ctrl+C stops everything.
# The bridge is for browsers without WebUSB (Firefox). Chrome or Edge reach the
# Crazyradio directly and only need the web server.
set -euo pipefail
cd "$(dirname "$(readlink -f "$0")")"

PORT=8765
BRIDGE_PORT=8766
HELPER_PORT=8767
# The Aerostack2 helper (OptiTrack take-off from the page) needs ROS and CW2's
# Aerostack2 install, set up as ~/.bashrc and brushless_env.bash do (no RMW or DDS
# settings there, domain 0). Not through an interactive shell: a background job
# with job control would be stopped by the terminal.
ROS_SETUP=/opt/ros/humble/setup.bash
CW2_SETUP=/home/drone/challenge_multi_drone_cw/install/setup.bash
PAGE="http://127.0.0.1:$PORT"
OPEN="${OPEN:-xdg-open}" # OPEN=echo ./start.sh prints the address instead of opening it

# True when something already listens on <port>. Looks at the socket table rather
# than connecting, which the bridge would log as a failed WebSocket handshake.
up() { ss -ltn "sport = :$1" | grep -q LISTEN; }

pids=()
cleanup() {
  if [ ${#pids[@]} -gt 0 ]; then
    echo
    echo "Stopping Flight Deck (a drone in the air is landed first; Ctrl+C again cuts its motors)."
    kill "${pids[@]}" 2>/dev/null || true
    wait 2>/dev/null || true
  fi
}
trap cleanup EXIT
trap 'exit 130' INT TERM

if up "$PORT"; then
  echo "Web server already running on port $PORT."
else
  python3 dev/serve.py --port "$PORT" &
  pids+=($!)
fi

if [ "${1:-}" = demo ]; then
  url="$PAGE/?demo=brushless&setup=flow"
else
  if up "$BRIDGE_PORT"; then
    echo "USB bridge already running on port $BRIDGE_PORT."
  else
    python3 dev/usb_bridge.py --port "$BRIDGE_PORT" --origin "$PAGE" &
    pids+=($!)
  fi
  url="$PAGE/?bridge=ws://127.0.0.1:$BRIDGE_PORT"
  if up "$HELPER_PORT"; then
    echo "Aerostack2 helper already running on port $HELPER_PORT."
  elif [ -f "$ROS_SETUP" ] && [ -f "$CW2_SETUP" ]; then
    (
      set +eu # ROS setup scripts are not written for -e / -u
      source "$ROS_SETUP"
      source "$CW2_SETUP" 2> >(grep -v dynamic_moving_objects >&2)
      export ROS_DOMAIN_ID=0
      exec python3 dev/as2_helper.py --port "$HELPER_PORT" --origin "$PAGE"
    ) &
    pids+=($!)
  else
    echo "No ROS or no CW2 install here: OptiTrack take-off from the page is off."
  fi
fi

for _ in $(seq 50); do up "$PORT" && break; sleep 0.1; done
up "$PORT" || { echo "The web server did not start: is port $PORT used by something else?"; exit 1; }

echo
echo "Flight Deck: $url"
echo "Leave this terminal open; Ctrl+C stops Flight Deck."
echo "Before starting Aerostack2 or cfclient yourself, press Disconnect in the page: one Crazyradio, one program."
"$OPEN" "$url" >/dev/null 2>&1 || echo "Open the address above in your browser."

if [ ${#pids[@]} -gt 0 ]; then
  wait
else
  echo "(Both were already running elsewhere: nothing to stop here.)"
fi

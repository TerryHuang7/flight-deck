#!/bin/bash
# Stop every process on ROS domain 42 (the simulator from up.sh), and nothing else.
pids=$(for p in /proc/[0-9]*; do [ -r "$p/environ" ] && tr '\0' '\n' < "$p/environ" 2>/dev/null | grep -qx 'ROS_DOMAIN_ID=42' && echo "${p#/proc/}"; done | grep -v -x -e "$$")
[ -z "$pids" ] && { echo "Nothing on ROS domain 42."; exit 0; }
kill -INT $pids 2>/dev/null; sleep 3
kill -TERM $(for p in $pids; do kill -0 "$p" 2>/dev/null && echo "$p"; done) 2>/dev/null; sleep 1
kill -KILL $(for p in $pids; do kill -0 "$p" 2>/dev/null && echo "$p"; done) 2>/dev/null
echo "Stopped the processes on ROS domain 42."

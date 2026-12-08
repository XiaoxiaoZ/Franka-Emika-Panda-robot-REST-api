#!/bin/bash
# Stop the physics-sim API server (:5120) and roslaunch (master :11320) -- by PID/port only.
HERE="$(cd "$(dirname "$0")" && pwd)"; source "$HERE/env.sh"
pid=$(ss -ltnp 2>/dev/null | awk -v a="127.0.0.1:$SIM_API_PORT" '$4==a{print $NF}' | grep -o 'pid=[0-9]*' | head -1 | cut -d= -f2)
[ -n "$pid" ] && kill -INT "$pid"
if [ -f "$SIM_DIR/roslaunch.pid" ]; then
  p=$(cat "$SIM_DIR/roslaunch.pid"); kill -INT "$p" 2>/dev/null
  for i in $(seq 1 30); do kill -0 "$p" 2>/dev/null || break; sleep 0.5; done
  kill -9 "$p" 2>/dev/null; rm -f "$SIM_DIR/roslaunch.pid"
fi
# gzserver and rosmaster can outlive roslaunch: kill the ones on OUR ports only
for port in 11365 "$SIM_MASTER_PORT"; do
  g=$(ss -ltnp 2>/dev/null | awk -v p=":$port" '$4 ~ p"$" {print $NF}' | grep -o 'pid=[0-9]*' | head -1 | cut -d= -f2)
  [ -n "$g" ] && kill -9 "$g"
done
echo "physics sim stopped"

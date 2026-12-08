#!/bin/bash
# Run a command inside the physics-sim ROS environment: tests/sim_physics/sh.sh <cmd...>
HERE="$(cd "$(dirname "$0")" && pwd)"; source "$HERE/env.sh"
exec "$@"

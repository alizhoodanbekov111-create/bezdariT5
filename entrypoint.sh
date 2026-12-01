#!/bin/bash
set -eo pipefail
case "${1:-run}" in
  ping) exec python3 /opt/go1/app/ping.py ;;
  T5|t5|run) ;;
  *) exec "$@" ;;
esac
source /opt/ros/humble/setup.bash
export RMW_IMPLEMENTATION="${RMW_IMPLEMENTATION:-rmw_cyclonedds_cpp}"
exec python3 /opt/go1/app/bringup.py

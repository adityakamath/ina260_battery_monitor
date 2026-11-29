#!/usr/bin/env bash
# Install the battery service as a systemd unit.
#   scripts/install-service.sh [--user NAME] [--config PARAMS.yaml]... [--dry-run]
# Needs sudo (writes /etc/systemd/system and /etc/ina260-battery-monitor). The service has no ROS in it: it runs with the
# system python3 and this package on PYTHONPATH, so source the workspace first (the path is taken from where the package
# is imported from). The unit file itself is static; the machine-specific values go in /etc/ina260-battery-monitor/environment.
set -euo pipefail
here="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
user=""; configs=(); dry=0
while [ $# -gt 0 ]; do
  case "$1" in
    --user) user="$2"; shift 2;;
    --config) configs+=("$2"); shift 2;;
    --dry-run) dry=1; shift;;
    *) echo "unknown option $1" >&2; exit 2;;
  esac
done
pythonpath="$(python3 -c 'import os, ina260_battery_monitor as m; print(os.path.dirname(os.path.dirname(m.__file__)))')"
[ ${#configs[@]} -gt 0 ] || configs=("$here/config/battery.yaml")
args=""; for c in "${configs[@]}"; do args="$args --config $(readlink -f "$c")"; done
env_file="PYTHONPATH=$pythonpath
CONFIGS=${args# }"
dropin=""
[ -z "$user" ] || dropin="[Service]
User=$user"
if [ $dry -eq 1 ]; then
  echo "# /etc/ina260-battery-monitor/environment"; echo "$env_file"
  [ -z "$dropin" ] || { echo "# /etc/systemd/system/ina260-battery-monitor.service.d/user.conf"; echo "$dropin"; }
  exit 0
fi
sudo install -d /etc/ina260-battery-monitor
echo "$env_file" | sudo tee /etc/ina260-battery-monitor/environment >/dev/null
sudo install -m 644 "$here/systemd/ina260-battery-monitor.service" /etc/systemd/system/ina260-battery-monitor.service
if [ -n "$dropin" ]; then
  sudo install -d /etc/systemd/system/ina260-battery-monitor.service.d
  echo "$dropin" | sudo tee /etc/systemd/system/ina260-battery-monitor.service.d/user.conf >/dev/null
fi
# `ina260_battery_status` on PATH: ament keeps executables under lib/<package>, and this one needs no ROS at all
sudo tee /usr/local/bin/ina260_battery_status >/dev/null <<'WRAPPER'
#!/bin/sh
PYTHONPATH="$(sed -n 's/^PYTHONPATH=//p' /etc/ina260-battery-monitor/environment 2>/dev/null)${PYTHONPATH:+:$PYTHONPATH}"
export PYTHONPATH
exec /usr/bin/python3 -m ina260_battery_monitor.status "$@"
WRAPPER
sudo chmod 755 /usr/local/bin/ina260_battery_status
sudo systemctl daemon-reload
sudo systemctl enable --now ina260-battery-monitor.service
echo "installed. Check it: ina260_battery_status   (journalctl -u ina260-battery-monitor)"

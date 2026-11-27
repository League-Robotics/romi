#!/usr/bin/env bash
# deploy.sh [HOST] — push romi_base to the running Romi, rebuild, restart.
#   ./deploy.sh              # jtl@romi.home
#   ./deploy.sh jtl@192.168.4.174
# Add --flash to also re-flash the 32U4 firmware (needs the Pi->32U4 USB cable).
set -euo pipefail
cd "$(dirname "$0")"
HOST=jtl@romi.home; FLASH=0
for a in "$@"; do case $a in --flash) FLASH=1 ;; *) HOST=$a ;; esac; done

rsync -az --delete --exclude __pycache__ --exclude .pytest_cache \
  romi_base/ "$HOST:romi_ws/src/romi_base/"
ssh "$HOST" bash -lc "'cd ~/romi_ws && colcon build --symlink-install --packages-select romi_base'"
if (( FLASH )); then
  ssh "$HOST" "sudo install -m 0644 ~/romi_ws/src/romi_base/firmware/romi_ros_fw.hex /opt/romi/romi_ros_fw.hex && \
               sudo install -m 0755 ~/romi_ws/src/romi_base/firmware/romi-flash-firmware /usr/local/sbin/ && \
               sudo romi-flash-firmware"
fi
ssh "$HOST" 'sudo systemctl restart romi-base && sleep 3 && systemctl --no-pager -l status romi-base | tail -5'

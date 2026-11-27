#!/usr/bin/env bash
# image/firstboot.sh — runs ON THE PI (as root) from romi-firstboot.service.
#
# Turns a fresh Ubuntu 24.04 card into the Romi: ROS 2 Kilted, the romi_base
# driver built in ~jtl/romi_ws, the romi-base service, and the 32U4 firmware
# (if the Pi->32U4 USB cable is plugged in). build-image.sh puts this script
# and the code in /boot/firmware/romi/. Safe to re-run; the unit re-runs it on
# every boot until it finishes. Log: /var/log/romi-firstboot.log
set -euo pipefail
exec >>/var/log/romi-firstboot.log 2>&1
echo "=== romi firstboot $(date -Is)"
set -x

SRC=/boot/firmware/romi
USER_NAME=jtl
HOME_DIR=/home/$USER_NAME
WS=$HOME_DIR/romi_ws
ROS_DISTRO=kilted
export DEBIAN_FRONTEND=noninteractive
APT=(apt-get -y -o DPkg::Lock::Timeout=1200)

# The Pi has no RTC: apt rejects the repos until the clock is right.
for _ in $(seq 120); do
  [[ "$(timedatectl show -p NTPSynchronized --value)" == yes ]] && break
  sleep 5
done
for _ in $(seq 120); do
  curl -fsI https://github.com >/dev/null 2>&1 && break
  sleep 5
done

# A power cut mid-install (motors browning out the Pi) leaves dpkg half done.
dpkg --configure -a || true
"${APT[@]}" -f install || true

# ── ROS 2 Kilted ──────────────────────────────────────────
"${APT[@]}" update
"${APT[@]}" install curl ca-certificates software-properties-common
add-apt-repository -y universe
if ! dpkg -s ros2-apt-source >/dev/null 2>&1; then
  ver=$(curl -fsSL https://api.github.com/repos/ros-infrastructure/ros-apt-source/releases/latest \
        | grep -F '"tag_name"' | awk -F'"' '{print $4}')
  codename=$(. /etc/os-release && echo "$VERSION_CODENAME")
  curl -fsSL -o /tmp/ros2-apt-source.deb \
    "https://github.com/ros-infrastructure/ros-apt-source/releases/download/${ver}/ros2-apt-source_${ver}.${codename}_all.deb"
  dpkg -i /tmp/ros2-apt-source.deb
fi
"${APT[@]}" update
"${APT[@]}" install \
  ros-$ROS_DISTRO-ros-base \
  ros-$ROS_DISTRO-teleop-twist-keyboard \
  ros-$ROS_DISTRO-joy ros-$ROS_DISTRO-teleop-twist-joy \
  python3-colcon-common-extensions python3-rosdep \
  python3-smbus2 i2c-tools avrdude rsync

# ── Shell environment (login shells, incl. `ssh romi.home bash -lc ...`) ──
install -m 0644 "$SRC/ros-env.sh" /etc/profile.d/ros-env.sh
grep -q ros-env.sh "$HOME_DIR/.bashrc" || \
  echo '[ -f /etc/profile.d/ros-env.sh ] && . /etc/profile.d/ros-env.sh' >> "$HOME_DIR/.bashrc"

# ── Hardware access ───────────────────────────────────────
getent group i2c >/dev/null || groupadd -r i2c
usermod -aG i2c,dialout "$USER_NAME"
# Ubuntu's i2c-tools rule only covers some kernels; make sure.
echo 'KERNEL=="i2c-[0-9]*", GROUP="i2c", MODE="0660"' > /etc/udev/rules.d/60-i2c.rules
udevadm control --reload && udevadm trigger --subsystem-match=i2c-dev || true

# ── romi_base workspace ───────────────────────────────────
install -d -o $USER_NAME -g $USER_NAME "$WS/src"
rsync -a --delete "$SRC/romi_base/" "$WS/src/romi_base/"
chown -R $USER_NAME:$USER_NAME "$WS"
sudo -u $USER_NAME -H bash -c "source /opt/ros/$ROS_DISTRO/setup.bash && cd $WS && colcon build --symlink-install"

# ── Firmware for the 32U4 ─────────────────────────────────
install -d /opt/romi /var/lib/romi
install -m 0644 "$SRC/romi_base/firmware/romi_ros_fw.hex" /opt/romi/romi_ros_fw.hex
install -m 0755 "$SRC/romi_base/firmware/romi-flash-firmware" /usr/local/sbin/romi-flash-firmware
rc=0; /usr/local/sbin/romi-flash-firmware /opt/romi/romi_ros_fw.hex || rc=$?
case $rc in
  0) echo "32U4 flashed" ;;
  2) echo "WARNING: no 32U4 on USB; firmware NOT flashed. Plug Pi->32U4 USB, run: sudo romi-flash-firmware" ;;
  *) echo "WARNING: firmware flash failed (rc=$rc); run: sudo romi-flash-firmware" ;;
esac

# ── Driver service ────────────────────────────────────────
install -m 0644 "$SRC/romi-base.service" /etc/systemd/system/romi-base.service
systemctl daemon-reload
systemctl enable romi-base.service
systemctl restart romi-base.service

touch /var/lib/romi/firstboot.done
echo "=== romi firstboot finished $(date -Is)"

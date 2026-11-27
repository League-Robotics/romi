#!/usr/bin/env bash
# image/build-image.sh — build build/romi.img: a Raspberry Pi 4 SD-card image
# for the Romi. Runs on macOS, no sudo (the image is attached with hdiutil).
#
# The image is stock Ubuntu 24.04 preinstalled server (arm64, raspi) plus, on
# its boot partition:
#   • cloud-init: hostname `romi`, Wi-Fi Robot_Garage with static IP
#     192.168.4.174 (DNS romi.home), eth0 DHCP, users `jtl` (your key) and
#     `ansible` (fleet key), NOPASSWD sudo
#   • romi/: this repo's romi_base package + firstboot.sh, which on first boot
#     installs ROS 2 Kilted, builds romi_base, flashes the 32U4 and starts the
#     romi-base service (~15-25 min, needs internet)
#
# Usage:
#   image/build-image.sh                 # -> build/romi.img
#   image/flash.sh /dev/diskN            # write it to the card (asks for sudo)
#
# Env / options:
#   -i IP     static wlan0 address        (default 192.168.4.174)
#   -n NAME   hostname                    (default romi)
#   -m IMG    Ubuntu .img.xz              (default ~/Downloads/ubuntu-24.04*-preinstalled-server-arm64+raspi.img.xz)
#   ROBOT_GARAGE_WIFI_PASSWORD  Wi-Fi PSK (default: read from busboom-home-network/.env)
#   HOME_NETWORK_REPO           path to busboom-home-network (for .env and the ansible key)
set -euo pipefail

HERE="$(cd "$(dirname "$0")" && pwd)"
REPO="$(cd "$HERE/.." && pwd)"
OUT_DIR="$REPO/build"
OUT="$OUT_DIR/romi.img"

NAME=romi
IP=192.168.4.174
PREFIX=23
GW=192.168.4.1
DNS=192.168.4.1
SSID=Robot_Garage
IMAGE=""
HN="${HOME_NETWORK_REPO:-$REPO/../../home-projects/busboom-home-network}"

while getopts "i:n:m:h" o; do
  case $o in
    i) IP=$OPTARG ;; n) NAME=$OPTARG ;; m) IMAGE=$OPTARG ;;
    *) sed -n '2,24p' "$0"; exit 0 ;;
  esac
done

die() { echo "ERROR: $*" >&2; exit 1; }
note() { echo "==> $*"; }

[[ "$(uname -s)" == Darwin ]] || die "macOS only (hdiutil/diskutil)."

# ── Inputs ────────────────────────────────────────────────
if [[ -z "$IMAGE" ]]; then
  IMAGE="$(ls -t "$HOME"/Downloads/ubuntu-24.04*-preinstalled-server-arm64+raspi.img.xz 2>/dev/null | head -1 || true)"
fi
[[ -f "$IMAGE" ]] || die "No Ubuntu image. Download ubuntu-24.04.x-preinstalled-server-arm64+raspi.img.xz from https://cdimage.ubuntu.com/ubuntu/releases/24.04/release/ or pass -m."

if [[ -z "${ROBOT_GARAGE_WIFI_PASSWORD:-}" && -f "$HN/.env" ]]; then
  raw="$(grep -E '^(export[[:space:]]+)?ROBOT_GARAGE_WIFI_PASSWORD=' "$HN/.env" | tail -1 || true)"
  raw="${raw#*=}"
  if [[ ${#raw} -ge 2 && ( ${raw:0:1} == "'" || ${raw:0:1} == '"' ) && ${raw: -1} == "${raw:0:1}" ]]; then
    raw="${raw:1:${#raw}-2}"
  fi
  ROBOT_GARAGE_WIFI_PASSWORD="$raw"
fi
[[ -n "${ROBOT_GARAGE_WIFI_PASSWORD:-}" ]] || die "ROBOT_GARAGE_WIFI_PASSWORD not set and not in $HN/.env"
PSK="${ROBOT_GARAGE_WIFI_PASSWORD//\\/\\\\}"; PSK="${PSK//\"/\\\"}"

OP_KEYS=()
# One key per line (eric.pub holds several); skip blanks and duplicates.
while IFS= read -r line; do
  [[ "$line" =~ ^(ssh-|ecdsa-|sk-) ]] || continue
  body="$(cut -d' ' -f2 <<<"$line")"
  [[ " ${SEEN:-} " == *" $body "* ]] && continue
  SEEN="${SEEN:-} $body"; OP_KEYS+=("$line")
done < <(cat "$HOME/.ssh/secretive-cortland.pub" "$HOME/.ssh/id_ed25519.pub" "$HN/config/keys/eric.pub" 2>/dev/null; echo)
(( ${#OP_KEYS[@]} )) || die "No public key for jtl (looked for ~/.ssh/secretive-cortland.pub, ~/.ssh/id_ed25519.pub)."
ANSIBLE_KEY=""
[[ -f "$HN/config/keys/ansible.pub" ]] && ANSIBLE_KEY="$(cat "$HN/config/keys/ansible.pub")"

# ── Decompress a fresh copy ───────────────────────────────
mkdir -p "$OUT_DIR"
note "Decompressing $(basename "$IMAGE") -> $OUT"
xz -dc "$IMAGE" > "$OUT.partial"
mv "$OUT.partial" "$OUT"

# ── Attach and mount the boot partition ───────────────────
note "Attaching image"
DEV="$(hdiutil attach -imagekey diskimage-class=CRawDiskImage -nomount "$OUT" | awk 'NR==1{print $1}')"
[[ "$DEV" == /dev/disk* ]] || die "hdiutil attach failed"
trap 'diskutil unmountDisk "$DEV" >/dev/null 2>&1 || true; hdiutil detach "$DEV" >/dev/null 2>&1 || true' EXIT
diskutil mount "${DEV}s1" >/dev/null
BOOT="$(diskutil info "${DEV}s1" | awk -F': *' '/Mount Point/{print $2}')"
[[ -f "$BOOT/config.txt" ]] || die "Boot partition not found on ${DEV}s1"
note "Boot partition at $BOOT"

# I2C to the 32U4 (Ubuntu ships it on; make sure).
grep -qE '^dtparam=i2c_arm=on' "$BOOT/config.txt" || printf '\n[all]\ndtparam=i2c_arm=on\n' >> "$BOOT/config.txt"

# ── cloud-init ────────────────────────────────────────────
cat > "$BOOT/network-config" <<EOF
version: 2
ethernets:
  eth0:
    dhcp4: true
    optional: true
wifis:
  wlan0:
    dhcp4: false
    optional: true
    regulatory-domain: US
    access-points:
      "$SSID":
        password: "$PSK"
    addresses:
      - $IP/$PREFIX
    routes:
      - to: default
        via: $GW
    nameservers:
      addresses: [$DNS]
      search: [home]
EOF

cat > "$BOOT/meta-data" <<EOF
instance-id: $NAME-$(date +%s)
local-hostname: $NAME
EOF

{
  echo "#cloud-config"
  echo "hostname: $NAME"
  echo "prefer_fqdn_over_hostname: false"
  echo "manage_etc_hosts: localhost"
  echo "timezone: America/Los_Angeles"
  echo "ssh_pwauth: false"
  echo "ssh_deletekeys: true"
  echo "package_update: false"
  echo "package_upgrade: false"
  echo "users:"
  echo "  - name: jtl"
  echo "    gecos: \"jtl (admin)\""
  echo "    shell: /bin/bash"
  echo "    groups: [adm, sudo, dialout, video, plugdev]"
  echo "    sudo: \"ALL=(ALL) NOPASSWD:ALL\""
  echo "    lock_passwd: true"
  echo "    ssh_authorized_keys:"
  for k in "${OP_KEYS[@]}"; do echo "      - \"$k\""; done
  if [[ -n "$ANSIBLE_KEY" ]]; then
    echo "  - name: ansible"
    echo "    gecos: \"Ansible automation account\""
    echo "    shell: /bin/bash"
    echo "    lock_passwd: true"
    echo "    sudo: \"ALL=(ALL) NOPASSWD:ALL\""
    echo "    ssh_authorized_keys:"
    echo "      - \"$ANSIBLE_KEY\""
  fi
  echo "runcmd:"
  echo "  - [ systemctl, enable, --now, ssh ]"
  echo "  - [ cp, /boot/firmware/romi/romi-firstboot.service, /etc/systemd/system/ ]"
  echo "  - [ systemctl, daemon-reload ]"
  echo "  - [ systemctl, enable, romi-firstboot.service ]"
  echo "  - [ systemctl, start, --no-block, romi-firstboot.service ]"
} > "$BOOT/user-data"

# ── The Romi code ─────────────────────────────────────────
note "Copying romi_base and first-boot files"
rm -rf "$BOOT/romi"; mkdir -p "$BOOT/romi"
rsync -rt --exclude __pycache__ --exclude .pytest_cache --exclude build --exclude install --exclude log \
  "$REPO/romi_base" "$BOOT/romi/"
cp "$HERE/firstboot.sh" "$HERE/ros-env.sh" "$HERE/romi-base.service" "$HERE/romi-firstboot.service" "$BOOT/romi/"
dot_clean -m "$BOOT" 2>/dev/null || true
find "$BOOT" -name '._*' -delete 2>/dev/null || true
sync

diskutil unmountDisk "$DEV" >/dev/null
hdiutil detach "$DEV" >/dev/null
trap - EXIT

note "Built $OUT ($(du -h "$OUT" | cut -f1)) for $NAME @ $IP on $SSID"
echo "Next: image/flash.sh /dev/diskN   (find N with: diskutil list external physical)"

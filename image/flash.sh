#!/usr/bin/env bash
# image/flash.sh /dev/diskN — write build/romi.img to an SD card (macOS).
# Erases the whole card. Refuses anything that is not an external disk of
# 64 GB or less. Asks for your sudo password for the raw write.
set -euo pipefail
REPO="$(cd "$(dirname "$0")/.." && pwd)"
IMG="$REPO/build/romi.img"
DEV="${1:-}"
die() { echo "ERROR: $*" >&2; exit 1; }

[[ "$DEV" =~ ^/dev/disk[0-9]+$ ]] || die "usage: $0 /dev/diskN   (see: diskutil list external physical)"
[[ -f "$IMG" ]] || die "no $IMG; run image/build-image.sh first"

info="$(diskutil info "$DEV")" || die "no such disk $DEV"
loc="$(awk -F': *' '/Device Location/{print $2; exit}' <<<"$info")"
bytes="$(sed -n 's/.*(\([0-9][0-9]*\) Bytes.*/\1/p' <<<"$info" | head -1)"
[[ "$loc" == External ]] || die "$DEV is '$loc', not External"
(( bytes <= 64000000000 )) || die "$DEV is larger than 64 GB; refusing"
(( bytes >= $(stat -f %z "$IMG") )) || die "$DEV is smaller than the image"

echo "Writing $IMG"
echo "     to $DEV ($(awk "BEGIN{printf \"%.1f\", $bytes/1e9}") GB, $(awk -F': *' '/Media Name/{print $2; exit}' <<<"$info"))"
echo "EVERYTHING ON $DEV WILL BE ERASED."
read -rp "Type the device again to confirm: " c
[[ "$c" == "$DEV" ]] || die "not confirmed"

diskutil unmountDisk "$DEV"
sudo dd if="$IMG" of="${DEV/disk/rdisk}" bs=4m status=progress
sync
diskutil eject "$DEV" || true
echo "Done. Put the card in the Romi's Pi 4 and power it from the Romi battery."
echo "First boot installs ROS (~15-25 min). Watch: ssh jtl@romi.home tail -f /var/log/romi-firstboot.log"

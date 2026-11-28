#!/usr/bin/env bash
# Build romi_ros_fw into romi_ros_fw.hex. The .hex is committed, so the Pi
# never needs a compiler: romi-flash-firmware flashes it with avrdude.
#
# Builds in a Linux container (Docker or OrbStack), because Arduino's macOS
# avr-gcc is an Intel-only binary that Apple-silicon Macs cannot run without
# Rosetta. Pinned: core pololu-a-star 5.1.0, Romi32U4 + PololuRPiSlave libs.
set -euo pipefail
cd "$(dirname "$0")"
docker run --rm -v "$PWD":/fw -w /fw debian:bookworm-slim bash -euc '
  apt-get update -qq && apt-get install -y -qq curl ca-certificates >/dev/null
  curl -fsSL https://raw.githubusercontent.com/arduino/arduino-cli/master/install.sh \
    | BINDIR=/usr/local/bin sh >/dev/null
  arduino-cli config init >/dev/null
  arduino-cli config add board_manager.additional_urls \
    https://files.pololu.com/arduino/package_pololu_index.json
  arduino-cli core update-index >/dev/null
  arduino-cli core install arduino:avr pololu-a-star:avr@5.1.0 >/dev/null
  arduino-cli lib install Romi32U4 PololuRPiSlave@2.0.0 >/dev/null
  arduino-cli compile --fqbn pololu-a-star:avr:a-star32U4 --output-dir /tmp/out romi_ros_fw
  cp /tmp/out/romi_ros_fw.ino.hex romi_ros_fw.hex
'
shasum -a 256 romi_ros_fw.hex

# AVR toolchain for the Romi 32U4 firmware size check (ticket 010).
#
# arduino-cli + the Pololu A-Star 32U4 board package (FQBN
# pololu-a-star:avr:a-star32U4, the board the Romi 32U4 control board uses) +
# the Pololu Romi32U4 library. Versions are pinned so the size numbers are
# reproducible. Builds natively on arm64 (Apple Silicon) and amd64.
#
# Build:  docker build -t romi-avr docker/avr
# (firmware/arduino/build-size-check.sh builds it on first use.)
FROM debian:bookworm-slim

ENV DEBIAN_FRONTEND=noninteractive \
    ARDUINO_CLI_VERSION=1.1.1

RUN apt-get update && apt-get install -y --no-install-recommends \
      curl ca-certificates python3 \
    && rm -rf /var/lib/apt/lists/*

RUN curl -fsSL https://raw.githubusercontent.com/arduino/arduino-cli/master/install.sh \
      | BINDIR=/usr/local/bin sh -s ${ARDUINO_CLI_VERSION}

RUN arduino-cli config init \
 && arduino-cli config add board_manager.additional_urls \
      https://files.pololu.com/arduino/package_pololu_index.json \
 && arduino-cli core update-index \
 && arduino-cli core install arduino:avr pololu-a-star:avr@5.1.0 \
 && arduino-cli lib install Romi32U4

WORKDIR /work

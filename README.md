# romi

ROS 2 for the Pololu Romi: a Raspberry Pi 4 on the Romi chassis with a Romi
32U4 Control Board. Replaces the WPILib Romi stack.

| | |
|---|---|
| Hostname | `romi` → `romi.home` (192.168.4.174, Wi-Fi `Robot_Garage`), eth0 DHCP |
| OS | Ubuntu 24.04 arm64 + ROS 2 Kilted, `ROS_DOMAIN_ID=42` (garage fleet) |
| Login | `ssh jtl@romi.home` (cortland key), `ansible@` (fleet key) |
| Service | `romi-base`: `/romi/cmd_vel` in; `/romi/odom`, `/romi/battery`, `/romi/buttons` out; `/romi/play` (buzzer notes; ignored, the serial protocol has no buzzer command); TF `romi/odom` → `romi/base_link` |

## Layout

Design: [docs/design/](docs/design/) (overview, specification, use cases, and the
gateway and simulator contracts).

| Path | Contents |
|---|---|
| `firmware/core/` | portable 32U4 firmware core (C++11, no heap): `include/romi_fw/` contracts, `src/{codec,motion,link}` and the `Firmware` facade |
| `firmware/arduino/` | the thin Arduino sketch and Hal for the 32U4, AVR size check |
| `sim/` | the simulated robot `romi_sim` (plant, ptys, control channel) |
| `protocol/` | `protocol.json` (the wire protocol table) and shared test `vectors/` |
| `python/` | pure-Python packages, a uv workspace: `romi_proto` (messages, codec), `romi_link` (link client), `romi_planner`, `romi_simtools` |
| `ros/` | ROS 2 packages: `romi_interfaces`, `romi_base`, `romi_wpilib_bridge`, `romi_web_gateway` |
| `web/`, `tools/` | browser pages; tools (synthetic camera, bench scripts) |
| `reference/` | vendored upstream references (WPILib Romi) |
| `compose/` | the simulated robot as one compose stack (`scripts/sim-up.sh`) |
| `docker/` | container images: `ros-kilted` (ROS), `avr` (size check), `robotpy` (WPILib), `e2e` and `e2e-browser` (test clients) |
| `scripts/` | `sim-up.sh`, `sim-down.sh`, `square-tour.sh`, `test-all.sh`, `ros-container.sh`, `tests.d/` |
| `tests/` | `cpp/` (doctest, per area), `integration/`, `e2e/` (end to end, level 70) |
| `legacy/` | the old I2C-link `romi_base` (ignored by colcon); see `legacy/romi_base_i2c/` |
| `image/`, `deploy.sh` | SD card image and deploy tooling (still the old I2C design, bench issue) |

## Run it without a robot

```sh
scripts/sim-up.sh        # simulated 32U4 + romi_base + WPILib bridge + web gateway + camera
scripts/sim-down.sh
```

`sim-up.sh` prints the web URL (the drive page works from a browser on the host).
How to run each test level, the square tour, the decoder and hand-injected faults,
and what simulation does not prove: [docs/running-the-simulation.md](docs/running-the-simulation.md).

Run the tests: `scripts/test-all.sh` (all levels) or `scripts/test-all.sh cpp`
(also `python`, `ros`, ...; each level is a script in `scripts/tests.d/`).
Python: `uv run pytest`. ROS packages build and test in a Kilted container:
`scripts/ros-container.sh colcon test`.

## Make a card

```sh
image/build-image.sh                 # -> build/romi.img (no sudo)
diskutil list external physical      # find the card
image/flash.sh /dev/disk4            # erases it; asks for sudo
```

The Wi-Fi PSK comes from `busboom-home-network/.env`
(`ROBOT_GARAGE_WIFI_PASSWORD`); the image in `build/` therefore contains it and is
git-ignored.

Put the card in the Pi and power it from the Romi (batteries in, power switch
on). **Never plug USB power into the Pi at the same time.** The first boot
installs ROS 2 and builds the driver, which takes about 15-25 minutes and needs
internet. Watch it:

```sh
ssh jtl@romi.home tail -f /var/log/romi-firstboot.log
```

For the 32U4 firmware to flash, a USB cable must run from a Pi USB port to the
32U4's micro-USB port (the 40-pin header carries only I2C and power). Without
it, first boot warns and carries on; plug it in later and run
`sudo romi-flash-firmware`.

## Drive it

```sh
ssh jtl@romi.home
ros2 run romi_base romi_drive 0.2 0 2      # forward 0.2 m/s for 2 s
ros2 run romi_base romi_drive 0 1.5 1      # spin left
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -r cmd_vel:=/romi/cmd_vel
ros2 topic echo /romi/battery
```

Without a login shell: `ssh jtl@romi.home bash -lc "'ros2 topic list'"`.

The robot stops if `cmd_vel` goes quiet for 0.5 s, and the firmware stops the
motors on its own if the Pi stops talking for 0.5 s.

## Change code

Edit `romi_base/`, then `./deploy.sh` (add `--flash` after changing the
firmware `.hex`).

`max_wheel_speed` (0.5 m/s, in [image/romi-base.service](image/romi-base.service))
is an unmeasured placeholder: drive at a known command, read `/romi/odom`, and
set it.

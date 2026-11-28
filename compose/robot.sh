#!/usr/bin/env bash
# The robot side in ONE container: the simulated 32U4 (romi_sim, real firmware)
# and romi_base. They share a container because the simulated serial ports are
# ptys, which are kernel objects of one machine and cannot be opened from
# another container. Everything else talks to this container over the compose
# network: ROS 2 (DDS) for romi_base, TCP port 7777 for the simulator's control
# and truth channel.
set -e
SIM=/work/build/linux/sim/romi_sim
USB=/sim/usb
UART=/sim/uart
mkdir -p /sim

"$SIM" --usb-pty "$USB" --uart-pty "$UART" --control-host 0.0.0.0 --control-port 7777 \
       --eeprom /sim/eeprom.bin --seed "${ROMI_SIM_SEED:-1}" &
SIM_PID=$!
trap 'kill $SIM_PID 2>/dev/null || true' EXIT

for _ in $(seq 100); do [ -e "$USB" ] && [ -e "$UART" ] && break; sleep 0.1; done
[ -e "$USB" ] || { echo "romi_sim did not create its ports" >&2; exit 1; }
echo "romi_sim up (pid $SIM_PID): usb=$USB uart=$UART control=0.0.0.0:7777"

# link_mode auto: discover which port the 32U4 answers on, as on the robot.
ros2 run romi_base romi_base --ros-args \
  -p link_mode:=auto -p usb_port:="$USB" -p uart_port:="$UART" &
BASE_PID=$!
# Either process ending ends the container (so a failure is visible).
wait -n "$SIM_PID" "$BASE_PID"

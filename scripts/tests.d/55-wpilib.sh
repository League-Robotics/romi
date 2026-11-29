#!/usr/bin/env bash
# Level 5 (WPILib): the RobotPy-in-container proof. Builds docker/robotpy
# (Ubuntu 24.04, RobotPy + HALSim WS extension), runs the bridge and a fake
# romi_base in the ROS container, and runs examples/wpilib_sample in a SECOND
# container on a docker network (the program on another host, UC-013).
# Proves connect, claim refusal, enable, motor output reaching wheel_cmd,
# encoders coming back, stop on disable, on process kill and on silence.
# Skipped (exit 77) without docker.
set -euo pipefail
cd "$(dirname "$0")/../.."
command -v docker >/dev/null 2>&1 || { echo "SKIP: docker not available"; exit 77; }

RP_IMAGE="${ROMI_ROBOTPY_IMAGE:-romi-robotpy}"
NET=romi-wpilib-net
ROS_C=romi-wpilib-ros
RP1=romi-wpilib-rp1
RP2=romi-wpilib-rp2
OUT=build/wpilib-proof
PKG=/work/ros/romi_wpilib_bridge

cleanup() {
  docker rm -f "$RP1" "$RP2" "$ROS_C" >/dev/null 2>&1 || true
  docker network rm "$NET" >/dev/null 2>&1 || true
}
trap cleanup EXIT
cleanup

docker image inspect "$RP_IMAGE" >/dev/null 2>&1 || docker build -t "$RP_IMAGE" docker/robotpy >&2
rm -rf "$OUT"; mkdir -p "$OUT"
EV=$OUT/events.jsonl; : > "$EV"
mark() { touch "$OUT/mark_$1"; sleep 0.3; }  # recorded by the fake, with its clock
wait_for() {  # wait_for <file> <regex> <seconds>
  local i; for ((i = 0; i < $3 * 10; i++)); do grep -q -E "$2" "$1" 2>/dev/null && return 0; sleep 0.1; done
  echo "timeout waiting for '$2' in $1" >&2; return 1
}
rosexec() { docker exec "$ROS_C" bash -c "source /opt/ros/kilted/setup.bash; source /work/ros/install/setup.bash; $*"; }
start_robot() {  # start_robot <name> <log>
  docker run --rm --name "$1" --network "$NET" -v "$PWD":/work -w /work/examples/wpilib_sample \
    -e HALSIMWS_HOST="$BRIDGE_IP" -e HALSIMWS_PORT=3300 "$RP_IMAGE" \
    robotpy sim --nogui --ws-client > "$2" 2>&1 &
}

docker run --rm "$RP_IMAGE" pip list 2>/dev/null | grep -i -E 'robotpy|wpilib|ntcore|wpi|websockets|pyfrc' > "$OUT/versions.txt"
docker run --rm "$RP_IMAGE" bash -c 'echo "arch=$(uname -m)"; . /etc/os-release; echo "os=$PRETTY_NAME"; python --version' >> "$OUT/versions.txt"
cat "$OUT/versions.txt"

docker network create "$NET" >/dev/null
ROMI_DOCKER_ARGS="--name $ROS_C --network $NET -e ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST" scripts/ros-container.sh bash -c "
  python3 $PKG/test/fake_romi_base.py /work/$EV --hold-claim other-driver --ctl /work/$OUT &
  ros2 run romi_wpilib_bridge romi_wpilib_bridge --ros-args -p host:=0.0.0.0 -p heartbeat_s:=1.0 &
  wait" > "$OUT/ros.log" 2>&1 &
wait_for "$OUT/ros.log" 'HALSim WebSocket server on' 120
wait_for "$EV" '"ready"' 20
# The HALSim WS client of RobotPy 2026.2.2 does not resolve host names (it kept
# retrying against ws://bridge:3300); it needs the bridge's IP address.
BRIDGE_IP=$(docker inspect -f "{{(index .NetworkSettings.Networks \"$NET\").IPAddress}}" "$ROS_C")
echo "bridge at $BRIDGE_IP:3300 (program runs in another container)"

# 1. program connects while another driver holds the robot: refused -> disabled
mark robot1_started
start_robot "$RP1" "$OUT/robot1.log"
wait_for "$OUT/ros.log" 'WPILib program connected' 60
wait_for "$OUT/robot1.log" 'ENABLED=0' 30
sleep 2
mark other_released
touch "$OUT/release_other"
wait_for "$EV" '"wheel_cmd"' 15
sleep 4
# 2. operator disables, then enables
mark disable
rosexec 'ros2 service call /romi_wpilib_bridge/enable std_srvs/srv/SetBool "{data: false}"' >/dev/null
sleep 1.5
mark enable
rosexec 'ros2 service call /romi_wpilib_bridge/enable std_srvs/srv/SetBool "{data: true}"' >/dev/null
sleep 2.5
# 3. kill the program process
mark kill1
docker kill "$RP1" >/dev/null
sleep 2
# 4. a second run: freeze the program (silence)
mark robot2_started
start_robot "$RP2" "$OUT/robot2.log"
wait_for "$OUT/robot2.log" 'ENABLED=1' 60
sleep 1
mark pause
docker pause "$RP2" >/dev/null
sleep 4
mark end
docker unpause "$RP2" >/dev/null 2>&1 || true

python3 ros/romi_wpilib_bridge/test/container/check_proof.py "$EV" "$OUT/robot1.log" "$OUT/robot2.log"

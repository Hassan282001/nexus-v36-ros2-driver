#!/bin/bash
# Full ROS 2 test of linak_steering + ps4_teleop on THIS computer, without the robot:
#   1. builds both packages in a scratch workspace (/tmp/nexus_ros2_test_ws, never in this repository),
#   2. starts the wheel-bus simulator (4 Sevcons + 8 LINAKs) on a SIMULATED bus,
#   3. starts the real launch file (joy_node + ps4_teleop + wheel_driver + vehicle_control),
#   4. drives the robot with a simulated PS4 controller and checks every step (ros2_check.py),
#   5. stops everything with Ctrl-C (SIGINT) and checks the clean switch-off.
# Ends with "RESULT: ALL PASSED" or "RESULT: FAILED". Paste the whole output back if it fails.
#
# Simulated bus (default): python-can "udp_multicast" between the processes of this computer.
# No CAN hardware, no sudo, no kernel module. Needs python3-can and python3-msgpack.
#   --vcan   use a virtual SocketCAN interface vcan0 instead (needs sudo once, see the README.md one folder up)
# Never uses a real CAN adapter: the simulator refuses any SocketCAN interface whose kernel type is not vcan.
# (no "set -u": the ROS setup scripts use unset variables)
HERE="$(cd "$(dirname "$0")" && pwd)"
OFFLINE="$(dirname "$HERE")"
DEFAULT_PKG="$(cd "$OFFLINE/.." && pwd)"     # repository root
PKG_DIR="${NEXUS_PKG_DIR:-$DEFAULT_PKG}"
WS=/tmp/nexus_ros2_test_ws
LOG=/tmp/nexus_ros2_test_logs
mkdir -p "$WS/src" "$LOG"

if [ "${1:-}" = "--vcan" ]; then
    IFACE=socketcan; CHANNEL=vcan0
    if ! ip link show vcan0 >/dev/null 2>&1; then
        echo "vcan0 missing. Create it once with:"
        echo "  sudo modprobe vcan && sudo ip link add dev vcan0 type vcan && sudo ip link set up vcan0"
        exit 2
    fi
else
    IFACE=udp_multicast; CHANNEL=239.74.163.2
fi

[ -d "$PKG_DIR/linak_steering" ] || { echo "packages not found in $PKG_DIR (set NEXUS_PKG_DIR)"; exit 2; }
[ -n "${ROS_DISTRO:-}" ] || source /opt/ros/lyrical/setup.bash
python3 -c "import can" 2>/dev/null || { echo "python3-can missing: sudo apt install python3-can"; exit 2; }
if [ "$IFACE" = udp_multicast ]; then
    python3 -c "import msgpack" 2>/dev/null || { echo "python3-msgpack missing (only for this test): sudo apt install python3-msgpack"; exit 2; }
fi
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-77}          # keep this test apart from other ROS programs
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST

echo "== build (in $WS)"
rm -rf "$WS/src/linak_steering" "$WS/src/ps4_teleop"
cp -r "$PKG_DIR/linak_steering" "$PKG_DIR/ps4_teleop" "$WS/src/"
(cd "$WS" && colcon build --event-handlers console_cohesion- > "$LOG/build.log" 2>&1) \
    && echo "PASS  colcon build" || { echo "FAIL  colcon build (see $LOG/build.log)"; tail -20 "$LOG/build.log"; exit 1; }
source "$WS/install/setup.bash"

# test copy of the config: only the CAN interface/channel changed
sed -e "s|^\(\s*can_channel:\).*|\1 \"$CHANNEL\"|" -e "s|^\(\s*can_interface:\).*|\1 \"$IFACE\"|" \
    "$PKG_DIR/linak_steering/config/wheel_system.yaml" > "$LOG/test_wheel_system.yaml"

set -m                                   # background jobs keep a normal Ctrl-C (SIGINT)
python3 "$OFFLINE/wheel_bus_sim.py" --interface "$IFACE" --channel "$CHANNEL" \
    --config "$LOG/test_wheel_system.yaml" > "$LOG/simulator.log" 2>&1 &
SIM=$!
sleep 1
ros2 launch ps4_teleop ps4_teleop.launch.py config:="$LOG/test_wheel_system.yaml" > "$LOG/launch.log" 2>&1 &
LAUNCH=$!
cleanup() { kill -INT $LAUNCH 2>/dev/null; sleep 3; kill $SIM 2>/dev/null; }
trap cleanup EXIT

echo "== checks through ROS 2 (simulated PS4 controller)"
python3 "$HERE/ros2_check.py"
CHECKS=$?

echo "== Ctrl-C (SIGINT) to the launch: clean switch-off"
kill -INT $LAUNCH
for _ in $(seq 1 30); do kill -0 $LAUNCH 2>/dev/null || break; sleep 1; done
trap - EXIT
kill $SIM 2>/dev/null
SHUT=0
grep -q "shutdown complete" "$LOG/launch.log" && echo "PASS  driver: wheels 0, brakes on, drives off, then OFF" \
    || { echo "FAIL  driver did not report 'shutdown complete'"; SHUT=1; }
for p in joy_node ps4_teleop wheel_driver vehicle_control; do
    grep -q "\[$p-[0-9]*\]: process has finished cleanly" "$LOG/launch.log" && echo "PASS  $p finished cleanly" \
        || { echo "FAIL  $p did not finish cleanly"; SHUT=1; }
done
if grep -q "Traceback" "$LOG/launch.log"; then echo "FAIL  a Python error (Traceback) in $LOG/launch.log"; SHUT=1
else echo "PASS  no Python errors in the log"; fi

echo "logs: $LOG (launch.log, simulator.log, build.log)"
if [ $CHECKS -eq 0 ] && [ $SHUT -eq 0 ]; then echo "RESULT: ALL PASSED"; else echo "RESULT: FAILED"; exit 1; fi

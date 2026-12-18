#!/usr/bin/env bash
# Full mission inside the container:
#   PX4 SITL (HIL to gazebo-rs at 127.0.0.1:4560) -> MIS_TAKEOFF_ALT=20 ->
#   arm/takeoff -> offboard circle loiter (r=20 m, 20 s) -> 5-lane lawnmower
#   sweep -> return home -> NAV_LAND -> wait disarm.
# Requires gazebo-rs to be running already (docker/entrypoint.sh starts it).
set -u

PX4_DIR="${PX4_DIR:-/opt/px4}"
APP_DIR="${APP_DIR:-/opt/gazebo-rs}"
LOG_DIR="${GZ_LOG_DIR:-$APP_DIR/logs}"
BIN="$PX4_DIR/bin"
LOG="$LOG_DIR/px4_mission_sweep.log"
mkdir -p "$LOG_DIR"

export PX4_SIM_HOST_ADDR=127.0.0.1
export PX4_SYS_AUTOSTART=10016
export PX4_SIM_MODEL=none
export PX4_INSTANCE=0
cd "$PX4_DIR" || exit 1
C="$BIN/px4-commander --instance 0"

PX4PID=""
MISSION_PID=""
cleanup() {
    if [ -n "$MISSION_PID" ]; then
        kill "$MISSION_PID" 2>/dev/null || true
    fi
    if [ -n "$PX4PID" ]; then
        kill "$PX4PID" 2>/dev/null || true
    fi
    for _ in $(seq 1 20); do
        pgrep -f "$BIN/px4" >/dev/null 2>&1 || break
        sleep 0.1
    done
    pkill -9 -f "$BIN/px4" 2>/dev/null || true
}
trap cleanup EXIT INT TERM

pkill -9 -f "$BIN/px4" 2>/dev/null || true
sleep 1
nohup "$BIN/px4" -d \
    -w "$PX4_DIR" \
    -s "$PX4_DIR/etc/init.d-posix/rcS" \
    > "$LOG" 2>&1 &
PX4PID=$!

echo "waiting HIL + Ready..."
for i in $(seq 1 90); do
    if grep -q "Ready for takeoff" "$LOG" 2>/dev/null; then
        echo "ready after ${i}s"
        break
    fi
    sleep 1
done
if ! grep -q "Ready for takeoff" "$LOG" 2>/dev/null; then
    echo "ERROR: PX4 SITL did not become ready; last log lines:" >&2
    tail -n 30 "$LOG" >&2 || true
    exit 1
fi
sleep 3

echo "==> takeoff altitude 20 m"
"$BIN/px4-param" set MIS_TAKEOFF_ALT 20 2>&1 | head -2 || true

# Started before arming so it owns the GCS link and relays the real PX4 mode
# and arming state to gazebo-rs for the whole flight.
echo "==> start mission/status relay script"
python3 "$APP_DIR/mission/sweep_land.py" 2>&1 &
MISSION_PID=$!
sleep 2

echo "==> arm (retry)"
for i in $(seq 1 15); do
    $C arm 2>&1 | head -2 || true
    sleep 1
    if $C status 2>/dev/null | grep -qE "Armed"; then
        echo "   armed after ${i}s"
        break
    fi
done

echo "==> takeoff"
$C takeoff 2>&1 | head -3 || true

echo "==> mission running (takeoff -> loiter -> sweep -> return -> land)"
wait "$MISSION_PID"
PYRC=$?
MISSION_PID=""
echo "mission script exit=$PYRC"

echo "waiting disarm..."
for i in $(seq 1 60); do
    if $C status 2>/dev/null | grep -qE "\[commander\] Disarmed"; then
        echo "   disarmed after ${i}s"
        break
    fi
    sleep 2
done

echo "=== commander/navigator lines ==="
grep -niE "commander|navigator|takeoff|land|disarm" "$LOG" | tail -15 || true

exit "$PYRC"

#!/usr/bin/env bash
# Entrypoint for the combined gazebo-rs + PX4 SITL image.
#
# Modes:
#   sim        gazebo-rs GUI + PX4 SITL (HIL connected, idle). Default.
#   mission    gazebo-rs GUI + full automated PX4 mission
#              (takeoff -> loiter -> sweep -> return -> land -> disarm).
#   gazebo     gazebo-rs only (HUD shows PX4 NO LINK).
#   verify     verify the mission CSV (default: $GZ_LOG_DIR/px4_sitl.csv).
#   shell      interactive bash inside the image.
#   <cmd...>   run any other command unchanged.
#
# Display:
#   By default the image keeps DISPLAY=:99 and this script starts a virtual
#   Xvfb screen (headless). For a real window forward your X11 / WSLg display:
#     -e DISPLAY=$DISPLAY -v /tmp/.X11-unix:/tmp/.X11-unix
set -euo pipefail

APP_DIR=/opt/gazebo-rs
PX4_DIR=/opt/px4
LOG_DIR="${GZ_LOG_DIR:-$APP_DIR/logs}"
export GZ_LOG_DIR="$LOG_DIR"
mkdir -p "$LOG_DIR"

log() { printf '[entrypoint] %s\n' "$*"; }

usage() {
    cat <<'EOF'
Usage: docker run ... gazebo-rs-px4 [sim|mission|gazebo|verify|shell]

  sim       Start gazebo-rs + PX4 SITL (HIL connected, idle). Default.
  mission   Start gazebo-rs and run the full automated PX4 mission.
  gazebo    Start gazebo-rs only (no PX4; HUD shows PX4 NO LINK).
  verify    Verify $GZ_LOG_DIR/px4_sitl.csv from a finished mission.
  shell     Open an interactive bash shell.
  <cmd...>  Run any other command verbatim.

Display: add `-e DISPLAY=$DISPLAY -v /tmp/.X11-unix:/tmp/.X11-unix` for a
visible window (Linux X11 / WSLg). Without it the container uses headless
Xvfb on :99. Mission outputs and screenshots go to /opt/gazebo-rs/logs
(override with -e GZ_LOG_DIR=... or mount a volume there).
EOF
}

# Headless virtual display when DISPLAY is the image default (:99).
start_display() {
    if [ "${DISPLAY:-:99}" = ":99" ]; then
        export DISPLAY=:99
        if command -v Xvfb >/dev/null 2>&1 && ! pgrep -x Xvfb >/dev/null 2>&1; then
            log "starting virtual display :99 (Xvfb ${GZ_XVFB_SCREEN:-1600x900x24})"
            Xvfb :99 -screen 0 "${GZ_XVFB_SCREEN:-1600x900x24}" \
                +extension GLX +extension RANDR > /tmp/xvfb.log 2>&1 &
            sleep 0.5
        fi
    fi
}

# Esri World Imagery may be used but not redistributed, so the mosaic is not
# baked into the image. Generate the whole scene (DEM height + albedo + meta)
# on first launch, from the simulator config's home position, unless the host
# mounted its own assets/terrain files. `tools/fetch_scene.py` needs network
# access and the rasterio/numpy/Pillow packages in the image's .venv.
ensure_imagery() {
    local name="${GZ_ALBEDO:-terrain_albedo.png}"
    if [ ! -f "$APP_DIR/assets/terrain/$name" ] \
       || [ ! -f "$APP_DIR/assets/terrain/terrain_height.png" ] \
       || [ ! -f "$APP_DIR/assets/terrain/terrain_meta.json" ]; then
        log "terrain scene incomplete; generating from config home with tools/fetch_scene.py ..."
        # fetch_scene.py resolves its --config path relative to the working
        # directory; run from the app dir so relative and absolute paths both work.
        (cd "$APP_DIR" && "$APP_DIR/.venv/bin/python" "$APP_DIR/tools/fetch_scene.py" \
            --config "$APP_DIR/config/px4_sitl.json" \
            --out "$APP_DIR/assets/terrain") || {
            echo "[entrypoint] ERROR: could not generate the terrain scene." >&2
            echo "[entrypoint] Run 'python tools/fetch_scene.py --config config/px4_sitl.json'" >&2
            echo "[entrypoint] on the host and mount" >&2
            echo "[entrypoint]   -v \"\$PWD/assets/terrain\":$APP_DIR/assets/terrain" >&2
            exit 1
        }
        log "terrain scene generated (height, albedo, meta)."
    fi
}

GZ_PID=""
PX4_PID=""

cleanup() {
    trap - EXIT INT TERM
    if [ -n "$PX4_PID" ] && kill -0 "$PX4_PID" 2>/dev/null; then
        kill "$PX4_PID" 2>/dev/null || true
        for _ in $(seq 1 20); do
            kill -0 "$PX4_PID" 2>/dev/null || break
            sleep 0.1
        done
        kill -9 "$PX4_PID" 2>/dev/null || true
    fi
    # PX4 can spawn module clients under $PX4_DIR/bin; make sure none survive.
    pkill -9 -f "$PX4_DIR/bin/" >/dev/null 2>&1 || true
    if [ -n "$GZ_PID" ] && kill -0 "$GZ_PID" 2>/dev/null; then
        kill "$GZ_PID" 2>/dev/null || true
        wait "$GZ_PID" 2>/dev/null || true
    fi
}
trap cleanup EXIT INT TERM

start_gazebo() {
    : > "$LOG_DIR/gazebo_rs.log"
    log "starting gazebo-rs (log: $LOG_DIR/gazebo_rs.log)"
    "$APP_DIR/gazebo-rs" >> "$LOG_DIR/gazebo_rs.log" 2>&1 &
    GZ_PID=$!
    local ok=0
    for _ in $(seq 1 240); do
        if ! kill -0 "$GZ_PID" 2>/dev/null; then
            echo "[entrypoint] ERROR: gazebo-rs exited during startup:" >&2
            tail -n 30 "$LOG_DIR/gazebo_rs.log" >&2 || true
            exit 1
        fi
        if grep -q "simulation bound:" "$LOG_DIR/gazebo_rs.log" 2>/dev/null; then
            ok=1
            break
        fi
        sleep 0.25
    done
    if [ "$ok" != 1 ]; then
        echo "[entrypoint] ERROR: gazebo-rs did not bind the HIL server within 60 s:" >&2
        tail -n 30 "$LOG_DIR/gazebo_rs.log" >&2 || true
        exit 1
    fi
    log "gazebo-rs ready (HIL TCP 4560, status relay TCP 18571)"
}

run_gazebo_only() {
    ensure_imagery
    start_gazebo
    log "running gazebo-rs only; close the window (Esc / X) or Ctrl+C to exit"
    local rc=0
    wait "$GZ_PID" || rc=$?
    GZ_PID=""
    return "$rc"
}

run_sim() {
    ensure_imagery
    start_gazebo
    (
        cd "$PX4_DIR"
        export PX4_SIM_HOST_ADDR=127.0.0.1
        export PX4_SYS_AUTOSTART=10016
        export PX4_SIM_MODEL=none
        export PX4_INSTANCE=0
        exec "$PX4_DIR/bin/px4" -d -w "$PX4_DIR" -s "$PX4_DIR/etc/init.d-posix/rcS"
    ) > "$LOG_DIR/px4_sitl_console.log" 2>&1 &
    PX4_PID=$!
    log "PX4 SITL started (log: $LOG_DIR/px4_sitl_console.log)"
    log "sim mode ready; close the gazebo-rs window (Esc / X) or Ctrl+C to exit"
    local rc=0
    wait -n "$GZ_PID" "$PX4_PID" || rc=$?
    log "process exited (status $rc); shutting down"
    return "$rc"
}

run_mission() {
    ensure_imagery
    start_gazebo
    local rc=0
    bash "$APP_DIR/mission/run_mission.sh" "$@" || rc=$?
    log "mission finished with status $rc"
    local hold="${GZ_HOLD_SEC:-3}"
    if [ "$hold" != "0" ]; then
        log "holding landed view for ${hold}s (set GZ_HOLD_SEC=0 to disable)"
        sleep "$hold" || true
    fi
    return "$rc"
}

start_display

cmd="${1:-sim}"
if [ $# -gt 0 ]; then
    shift
fi
case "$cmd" in
    sim)            run_sim ;;
    mission)        run_mission "$@" ;;
    gazebo)         run_gazebo_only ;;
    verify)         GZ_LOG_DIR="$LOG_DIR" "$APP_DIR/.venv/bin/python" "$APP_DIR/mission/verify_sweep.py" "$@" ;;
    shell|bash)     exec /bin/bash "$@" ;;
    help|-h|--help) usage ;;
    *)              exec "$cmd" "$@" ;;
esac

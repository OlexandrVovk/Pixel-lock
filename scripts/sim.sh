#!/usr/bin/env bash
# Launch Gazebo + ArduCopter SITL (with MAVProxy) in one go. Run inside WSL.
#
#   scripts/sim.sh [options] [-- extra sim_vehicle.py args]
#
#   --world FILE     world SDF, looked up in GZ_SIM_RESOURCE_PATH   (default: iris_runway.sdf)
#   --frame NAME     sim_vehicle.py frame                           (default: gazebo-iris)
#   --params FILE    extra ArduPilot param file, can repeat
#   --headless       Gazebo server only, no GUI window
#   --wipe           wipe SITL eeprom so default params are reloaded
#   --no-console     plain MAVProxy prompt, no console/map windows
#
# Ctrl+C or quitting MAVProxy stops everything. Logs: $FPVSIM_STATE/logs, SITL state: $FPVSIM_STATE/sitl.
set -euo pipefail

# shellcheck source=env.sh
source "$(dirname "${BASH_SOURCE[0]}")/env.sh"

WORLD=iris_runway.sdf
FRAME=gazebo-iris
PARAM_FILES=()
HEADLESS=0
WIPE=0
CONSOLE=1
EXTRA=()

while (($#)); do
    case $1 in
        --world)      WORLD=$2; shift 2 ;;
        --frame)      FRAME=$2; shift 2 ;;
        --params)     PARAM_FILES+=("$(realpath "$2")"); shift 2 ;;
        --headless)   HEADLESS=1; shift ;;
        --wipe)       WIPE=1; shift ;;
        --no-console) CONSOLE=0; shift ;;
        --)           shift; EXTRA=("$@"); break ;;
        -h|--help)    sed -n '2,15p' "$0"; exit 0 ;;
        *)            echo "unknown option: $1 (see --help)" >&2; exit 2 ;;
    esac
done

# Resolve the world file to read its <world name>, which names the gz topics.
WORLD_PATH=""
if [[ -f $WORLD ]]; then
    WORLD_PATH=$(realpath "$WORLD")
else
    IFS=: read -ra dirs <<<"$GZ_SIM_RESOURCE_PATH"
    for d in "${dirs[@]}"; do [[ -f $d/$WORLD ]] && { WORLD_PATH=$d/$WORLD; break; }; done
fi
[[ -n $WORLD_PATH ]] || { echo "world not found: $WORLD" >&2; exit 1; }
WORLD_NAME=$(grep -oP '<world\s+name="\K[^"]+' "$WORLD_PATH" | head -1)

mkdir -p "$FPVSIM_STATE/logs" "$FPVSIM_STATE/sitl"
GZ_LOG=$FPVSIM_STATE/logs/gz.log

gz_args=(sim -r -v3 "$WORLD_PATH")
((HEADLESS)) && gz_args=(sim -s -r -v3 "$WORLD_PATH")

# Own session (SID = GZ_PID). gz forks its server and GUI into separate process groups
# (setpgid), so a group kill misses them, but they stay in this session.
setsid gz "${gz_args[@]}" >"$GZ_LOG" 2>&1 &
GZ_PID=$!

cleanup() {
    trap - EXIT INT TERM HUP
    # The terminal may already be gone (window closed, tmux killed): a failing echo must not
    # abort cleanup under `set -e` and leave Gazebo running.
    set +e
    if pgrep -s "$GZ_PID" >/dev/null; then
        echo "stopping Gazebo..." 2>/dev/null
        # The gz launcher stops its children itself on INT (and escalates to KILL); give it time.
        kill -INT "$GZ_PID" 2>/dev/null || true
        for _ in {1..60}; do pgrep -s "$GZ_PID" >/dev/null || break; sleep 0.25; done
        pkill -KILL -s "$GZ_PID" 2>/dev/null || true
    fi
    # Normally sim_vehicle.py stops the vehicle itself; this catches the rest. Exact path, so
    # SITL instances from other ArduPilot checkouts are not touched.
    pkill -KILL -f "^$ARDUPILOT_HOME/build/sitl/bin/arducopter " 2>/dev/null || true
}
trap cleanup EXIT INT TERM HUP

echo "Gazebo: $WORLD_PATH (world '$WORLD_NAME'), log: $GZ_LOG"
for i in {1..90}; do
    kill -0 "$GZ_PID" 2>/dev/null || { echo "Gazebo exited, see $GZ_LOG" >&2; tail -20 "$GZ_LOG" >&2; exit 1; }
    gz topic -l 2>/dev/null | grep -qx "/world/$WORLD_NAME/clock" && break
    sleep 1
done
((i < 90)) || { echo "Gazebo did not come up in 90 s, see $GZ_LOG" >&2; exit 1; }
echo "Gazebo is up (${i}s)"

sv_args=(-v ArduCopter -f "$FRAME" --model JSON -N --use-dir "$FPVSIM_STATE/sitl")
((WIPE)) && sv_args+=(-w)
((CONSOLE)) && sv_args+=(--console --map)
for p in "${PARAM_FILES[@]}"; do sv_args+=("--add-param-file=$p"); done

# ArduCopter runs in the background with output in a log, not in an extra terminal window.
: >"$FPVSIM_STATE/logs/arducopter.log"
export SITL_RITW_TERMINAL="bash $FPVSIM_ROOT/scripts/sitl_bg.sh"
echo "ArduCopter log: $FPVSIM_STATE/logs/arducopter.log"

cd "$FPVSIM_STATE/sitl"
python "$ARDUPILOT_HOME/Tools/autotest/sim_vehicle.py" "${sv_args[@]}" "${EXTRA[@]}"

#!/usr/bin/env bash
# Launch Gazebo + ArduCopter SITL (with MAVProxy) in one go. Run inside WSL.
#
#   scripts/sim.sh [options] [-- extra sim_vehicle.py args]
#
#   --preset NAME    fpv: FPV quad in fpv_field (default) | iris: stock iris in iris_runway
#   --world FILE     world SDF, looked up in GZ_SIM_RESOURCE_PATH   (overrides the preset)
#   --frame NAME     sim_vehicle.py frame                           (overrides the preset)
#   --params FILE    extra ArduPilot param file, can repeat         (added to the preset's)
#   --view MODE      fpv: FPV camera window with OSD, Gazebo without GUI (default for fpv)
#                    gazebo: Gazebo GUI (default for iris) | both | none
#   --headless       same as --view none
#   --rc SOURCE      tx: transmitter via tools/rc_bridge.py on Windows, with failsafe relay
#                    (default for fpv) | mavproxy: MAVProxy's RC (default for iris, scripts)
#   --wipe           wipe SITL eeprom so default params are reloaded
#   --no-console     plain MAVProxy prompt, no console/map windows
#   --cam WxH        FPV camera resolution, e.g. 1280x720 or 1920x1080 (default: the model's 640x480)
#   --target-size M  real width of the tracked target in metres (the ring: 7.8), for the pursuit
#                    autopilot's range estimate; see "Autonomous pursuit" in the README
#   --gpu            render the camera on the GPU (WSLg D3D12, Ogre 1.x); not with the Gazebo GUI
#
# Ctrl+C or closing the terminal stops everything. Logs: $FPVSIM_STATE/logs,
# SITL state (eeprom, flight logs) per preset: $FPVSIM_STATE/sitl-<preset>.
set -euo pipefail

# shellcheck source=env.sh
source "$(dirname "${BASH_SOURCE[0]}")/env.sh"

PRESET=fpv
WORLD=""
FRAME=""
PARAM_FILES=()
VIEW=""
RC=""
CAM=""
TARGET_SIZE=0
GPU=${FPVSIM_GPU:-0}
WIPE=0
CONSOLE=1
EXTRA=()

while (($#)); do
    case $1 in
        --preset)     PRESET=$2; shift 2 ;;
        --world)      WORLD=$2; shift 2 ;;
        --frame)      FRAME=$2; shift 2 ;;
        --params)     PARAM_FILES+=("$(realpath "$2")"); shift 2 ;;
        --view)       VIEW=$2; shift 2 ;;
        --headless)   VIEW=none; shift ;;
        --rc)         RC=$2; shift 2 ;;
        --cam)        CAM=$2; shift 2 ;;
        --target-size) TARGET_SIZE=$2; shift 2 ;;
        --gpu)        GPU=1; shift ;;
        --wipe)       WIPE=1; shift ;;
        --no-console) CONSOLE=0; shift ;;
        --)           shift; EXTRA=("$@"); break ;;
        -h|--help)    sed -n '2,25p' "$0"; exit 0 ;;
        *)            echo "unknown option: $1 (see --help)" >&2; exit 2 ;;
    esac
done

case $PRESET in
    fpv)  : "${WORLD:=fpv_field.sdf}";   : "${FRAME:=quad}";        : "${VIEW:=fpv}";    : "${RC:=tx}"
          PARAM_FILES=("$FPVSIM_ROOT/config/fpv_quad.parm" "${PARAM_FILES[@]}") ;;
    iris) : "${WORLD:=iris_runway.sdf}"; : "${FRAME:=gazebo-iris}"; : "${VIEW:=gazebo}"; : "${RC:=mavproxy}" ;;
    *)    echo "unknown preset: $PRESET (fpv | iris)" >&2; exit 2 ;;
esac
case $VIEW in
    fpv|gazebo|both|none) ;;
    *) echo "unknown view: $VIEW (fpv | gazebo | both | none)" >&2; exit 2 ;;
esac
case $RC in
    tx|mavproxy) ;;
    *) echo "unknown rc source: $RC (tx | mavproxy)" >&2; exit 2 ;;
esac
# GPU rendering through WSLg's D3D12 driver. The Gazebo GUI on d3d12 hard-froze this laptop
# (Intel Arc 140T) once, so the GPU is only used for the server-side camera, never the GUI.
if [[ $GPU == 1 ]]; then
    if [[ $VIEW == gazebo || $VIEW == both ]]; then
        echo "--gpu is only for the camera: the Gazebo GUI on d3d12 froze this machine. Use --view fpv|none." >&2
        exit 2
    fi
    export GALLIUM_DRIVER=d3d12
else
    unset GALLIUM_DRIVER
fi
SITL_DIR=$FPVSIM_STATE/sitl-$PRESET

# One simulation at a time: a second one would fight over the same ports, gz topics, logs and
# SITL state, and its cleanup could hit the first one's processes.
# (`|| true`: grep finding nothing is the normal case and must not trip `set -e -o pipefail`.)
busy=$(ss -Hlntu 2>/dev/null | awk '{print $5}' | grep -E ':(5501|5510|5760|9002)$' | sort -u | tr '\n' ' ' || true)
if [[ -n $busy ]]; then
    echo "another simulation seems to be running (ports in use: $busy). Stop it first:" >&2
    pgrep -af "gz sim|arducopter|sim_vehicle|rc_relay" >&2 || true
    exit 1
fi

mkdir -p "$FPVSIM_STATE/logs" "$SITL_DIR"

# Camera resolution: a copy of the quad model with another <image> size, found first on the
# resource path. The repo's model stays as it is.
OVERRIDE=$FPVSIM_STATE/override
rm -rf "$OVERRIDE"
if [[ -n $CAM ]]; then
    [[ $CAM =~ ^([0-9]+)x([0-9]+)$ ]] || { echo "--cam wants WxH, e.g. 1920x1080" >&2; exit 2; }
    mkdir -p "$OVERRIDE/fpv_quad"
    cp "$FPVSIM_ROOT/models/fpv_quad/model.config" "$OVERRIDE/fpv_quad/"
    sed -E "s#<image><width>[0-9]+</width><height>[0-9]+</height>#<image><width>${BASH_REMATCH[1]}</width><height>${BASH_REMATCH[2]}</height>#" \
        "$FPVSIM_ROOT/models/fpv_quad/model.sdf" >"$OVERRIDE/fpv_quad/model.sdf"
    grep -q "<width>${BASH_REMATCH[1]}</width>" "$OVERRIDE/fpv_quad/model.sdf" ||
        { echo "could not set the camera resolution in the model" >&2; exit 1; }
    export GZ_SIM_RESOURCE_PATH="$OVERRIDE:$GZ_SIM_RESOURCE_PATH"
    echo "FPV camera: ${CAM}"
fi

# Our Gazebo plugins (incremental build, quick when nothing changed).
if ! "$FPVSIM_ROOT/scripts/build_plugins.sh" >"$FPVSIM_STATE/logs/build.log" 2>&1; then
    echo "plugin build failed:" >&2; tail -30 "$FPVSIM_STATE/logs/build.log" >&2; exit 1
fi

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

# On d3d12, ogre2 crashes in the driver when it reads camera frames back (libd3d12core.so,
# AsyncTextureTicket::downloadFromGpu); Ogre 1.x reads them back fine. Same world, other engine.
if [[ $GPU == 1 ]]; then
    mkdir -p "$OVERRIDE/worlds"
    sed 's#<render_engine>ogre2</render_engine>#<render_engine>ogre</render_engine>#' \
        "$WORLD_PATH" >"$OVERRIDE/worlds/$(basename "$WORLD_PATH")"
    WORLD_PATH=$OVERRIDE/worlds/$(basename "$WORLD_PATH")
    grep -q '<render_engine>ogre</render_engine>' "$WORLD_PATH" ||
        echo "note: the world sets no ogre2 render engine, --gpu keeps its engine" >&2
    echo "Rendering: GPU (d3d12, Ogre 1.x)"
fi

GZ_LOG=$FPVSIM_STATE/logs/gz.log

# Gazebo's own GUI renders the whole 3D scene, which on CPU rendering costs as much as the FPV
# camera itself: only start it when asked for.
case $VIEW in
    gazebo|both) gz_args=(sim -r -v3 "$WORLD_PATH") ;;
    *)           gz_args=(sim -s -r -v3 "$WORLD_PATH") ;;
esac

# Own session (SID = GZ_PID). gz forks its server and GUI into separate process groups
# (setpgid), so a group kill misses them, but they stay in this session.
setsid gz "${gz_args[@]}" >"$GZ_LOG" 2>&1 &
GZ_PID=$!

cleanup() {
    trap - EXIT INT TERM HUP
    # The terminal may already be gone (window closed, tmux killed): a failing echo must not
    # abort cleanup under `set -e` and leave Gazebo running.
    set +e
    [[ -n ${VIEWER_PID:-} ]] && kill "$VIEWER_PID" 2>/dev/null
    [[ -n ${RELAY_PID:-} ]] && kill "$RELAY_PID" 2>/dev/null
    if pgrep -s "$GZ_PID" >/dev/null; then
        echo "stopping Gazebo..." 2>/dev/null
        if [[ $GPU == 1 ]]; then
            # On d3d12 the gz server segfaults in its orderly shutdown, and WSL then saves a
            # ~600 MB crash dump to Windows (ulimit does not stop WSL's dump collector). The
            # server has nothing to save here, so skip the shutdown: KILL never dumps core.
            pkill -KILL -s "$GZ_PID" 2>/dev/null || true
        else
            # The gz launcher stops its children itself on INT (and escalates to KILL); give it time.
            kill -INT "$GZ_PID" 2>/dev/null || true
            for _ in {1..60}; do pgrep -s "$GZ_PID" >/dev/null || break; sleep 0.25; done
            pkill -KILL -s "$GZ_PID" 2>/dev/null || true
        fi
    fi
    # The SITL side: ArduCopter, sim_vehicle.py and MAVProxy, whose console and map processes
    # survive both Ctrl+C and a closed terminal (and an orphaned MAVProxy started with --sitl
    # would keep sending RC to the next simulation). Only this run's processes: started in our
    # SITL directory, in our terminal session, with one of those command lines. The vehicle is
    # not our descendant any more (its launcher exits), hence no process-tree walk.
    local pid sid
    sid=$(ps -o sid= -p $$ | tr -d ' ')
    for pid in $(pgrep -s "$sid" -f "arducopter|mavproxy|sim_vehicle"); do
        [[ $pid == "$$" || $pid == "$PPID" ]] && continue
        if [[ $(readlink "/proc/$pid/cwd") == "$SITL_DIR" ]]; then
            kill -KILL "$pid" 2>/dev/null
        fi
    done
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

sv_args=(-v ArduCopter -f "$FRAME" --model JSON -N --use-dir "$SITL_DIR")
((WIPE)) && sv_args+=(-w)
((CONSOLE)) && sv_args+=(--console --map)
for p in "${PARAM_FILES[@]}"; do sv_args+=("--add-param-file=$p"); done

# FPV view: camera straight from Gazebo, OSD from a MAVLink stream MAVProxy forwards to 14552.
if [[ $VIEW == fpv || $VIEW == both ]]; then
    python "$FPVSIM_ROOT/tools/fpv_view.py" --target-size "$TARGET_SIZE" \
        --auto-log "$FPVSIM_STATE/logs/autoflight.csv" >"$FPVSIM_STATE/logs/fpv_view.log" 2>&1 &
    VIEWER_PID=$!
    # MAVProxy requests telemetry at 4 Hz by default: too choppy for roll/pitch on the OSD.
    sv_args+=(--out=127.0.0.1:14552 --mavproxy-args=--streamrate=20)
    echo "FPV view: keys f fullscreen, o OSD, s screenshot, q close; log: $FPVSIM_STATE/logs/fpv_view.log"
fi

# Transmitter: the Windows bridge sends to the relay on :5510, the relay feeds SITL's RC port and
# applies receiver-style failsafe. MAVProxy must not send RC to SITL as well (--no-rcin).
if [[ $RC == tx ]]; then
    python "$FPVSIM_ROOT/tools/rc_relay.py" >"$FPVSIM_STATE/logs/rc_relay.log" 2>&1 &
    RELAY_PID=$!
    sv_args+=(--no-rcin)
    echo "RC: start the bridge on Windows:  python tools\\rc_bridge.py   (relay log: $FPVSIM_STATE/logs/rc_relay.log)"
fi

# ArduCopter runs in the background with output in a log, not in an extra terminal window.
: >"$FPVSIM_STATE/logs/arducopter.log"
export SITL_RITW_TERMINAL="bash $FPVSIM_ROOT/scripts/sitl_bg.sh"
echo "ArduCopter log: $FPVSIM_STATE/logs/arducopter.log"

cd "$SITL_DIR"
python "$ARDUPILOT_HOME/Tools/autotest/sim_vehicle.py" "${sv_args[@]}" "${EXTRA[@]}"

# shellcheck shell=bash
# Environment for the FPV simulator. Source it, don't run it:
#   source scripts/env.sh
# Every path can be overridden by exporting the variable before sourcing.

FPVSIM_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
export FPVSIM_ROOT

export ARDUPILOT_HOME="${ARDUPILOT_HOME:-$HOME/ardupilot}"                  # Copter-4.7.3, built for SITL
export ARDUPILOT_GAZEBO_HOME="${ARDUPILOT_GAZEBO_HOME:-$HOME/ardupilot_gazebo}"
export FPVSIM_VENV="${FPVSIM_VENV:-$HOME/venvs/sim}"                        # MAVProxy, pymavlink, empy
export FPVSIM_STATE="${FPVSIM_STATE:-$HOME/.fpvsim}"                        # SITL eeprom, logs (Linux FS)

# Rendering: CPU (llvmpipe) by default. GPU via WSLg D3D12 is opt-in (FPVSIM_GPU=1, or
# `sim.sh --gpu`, which also switches the camera to Ogre 1.x): on this laptop (Intel Arc 140T) a
# Gazebo GUI run with d3d12 hard-froze Windows, so sim.sh never uses the GPU for the GUI.
if [[ ${FPVSIM_GPU:-0} == 1 ]]; then
    export GALLIUM_DRIVER=d3d12
else
    unset GALLIUM_DRIVER
fi
export GZ_VERSION=harmonic

_fpvsim_prepend() {  # _fpvsim_prepend VAR dir...  (prepend, skip dirs already present)
    local var=$1; shift
    local cur=${!var:-} d
    for d in "$@"; do
        case ":$cur:" in *":$d:"*) ;; *) cur="$d${cur:+:$cur}" ;; esac
    done
    export "$var=$cur"
}
_fpvsim_prepend GZ_SIM_SYSTEM_PLUGIN_PATH "$ARDUPILOT_GAZEBO_HOME/build" "$FPVSIM_STATE/build/plugins"
_fpvsim_prepend GZ_SIM_RESOURCE_PATH \
    "$ARDUPILOT_GAZEBO_HOME/worlds" "$ARDUPILOT_GAZEBO_HOME/models" \
    "$FPVSIM_ROOT/worlds" "$FPVSIM_ROOT/models"
unset -f _fpvsim_prepend

# shellcheck disable=SC1091
source "$FPVSIM_VENV/bin/activate"

# Our fresh ArduPilot first, so a bare sim_vehicle.py never picks up another checkout.
export PATH="$ARDUPILOT_HOME/Tools/autotest:$PATH"

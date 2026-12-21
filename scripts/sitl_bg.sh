#!/usr/bin/env bash
# Used by sim.sh as SITL_RITW_TERMINAL: sim_vehicle.py hands us a script that starts the vehicle
# binary. Run it in place (sim_vehicle already backgrounds us) with output to a log file, instead
# of an extra xterm/tmux window that sim_vehicle cannot clean up.
exec "$1" >>"${FPVSIM_STATE:-$HOME/.fpvsim}/logs/arducopter.log" 2>&1

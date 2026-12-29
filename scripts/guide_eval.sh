#!/usr/bin/env bash
# Closed-loop test of the pursuit autopilot on the fly-through ring, headless apart from the FPV
# view in --source tracker. Starts the simulation itself, runs tools/guide_eval.py, stops everything.
#
#   scripts/guide_eval.sh [--source gt|tracker] [--name NAME] [guide_eval.py options...]
#
# Needs the simulation not to be running (it would share its ports): the script checks and refuses.
# Results: ~/.fpvsim/guide_eval/<name>.json (+ _track.json, .csv of the autopilot, viewer log, frames).
set -uo pipefail
HERE=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
ROOT=$(dirname "$HERE")
running() { pgrep -x arducopter >/dev/null || pgrep -f "^gz sim" >/dev/null; }
if running; then echo "A simulation is already running: stop it first." >&2; exit 1; fi
source "$HERE/env.sh"
SESSION=fpvsim_guide
tmux new-session -d -s $SESSION -x 200 -y 50 \
    "bash $ROOT/scripts/sim.sh --view none --rc mavproxy --no-console --wipe -- --out=127.0.0.1:14551 --out=127.0.0.1:14552 --mavproxy-args=--streamrate=20; sleep 900"
for i in $(seq 1 120); do pgrep -x arducopter >/dev/null && break; sleep 1; done
sleep 3
timeout 300 python -u "$ROOT/tools/guide_eval.py" "$@"
rc=$?
tmux kill-session -t $SESSION 2>/dev/null
for i in $(seq 1 60); do running || break; sleep 0.5; done
if running; then echo "LEFTOVER processes:"; pgrep -af "^gz sim|arducopter"; else echo "CLEAN"; fi
exit $rc

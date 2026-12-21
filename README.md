# Pixel-lock

FPV simulator: Gazebo Harmonic + ArduCopter SITL in WSL (Ubuntu 24.04).

The story of how it was built (decisions, dead ends, measurements): [docs/devlog.md](docs/devlog.md).

## Requirements (inside WSL)

| Component | Location | Notes |
|---|---|---|
| Gazebo Harmonic, ROS 2 Jazzy | system packages | |
| ArduPilot **Copter-4.7.3** | `~/ardupilot` | `./waf configure --board sitl && ./waf copter` |
| ardupilot_gazebo plugin | `~/ardupilot_gazebo/build` | `GZ_VERSION=harmonic`, cmake + make |
| Python environment | `~/venvs/sim` | MAVProxy, pymavlink, empy 3.3.4 |

All paths can be overridden with `ARDUPILOT_HOME`, `ARDUPILOT_GAZEBO_HOME`, `FPVSIM_VENV`,
`FPVSIM_STATE` (see `scripts/env.sh`). The project does not modify `~/.bashrc` or `~/.profile`.

## Running

```bash
cd /mnt/c/pixel-lock
./scripts/sim.sh              # FPV quad in fpv_field: Gazebo (GUI) + ArduCopter SITL + MAVProxy
./scripts/sim.sh --wipe       # same, after editing config/fpv_quad.parm (reloads default params)
./scripts/sim.sh --preset iris   # stock ArduPilot iris in iris_runway, for comparison
./scripts/sim.sh --help       # also: --world, --frame, --params, --headless, --no-console
```

`sim.sh` builds the project's Gazebo plugins (`plugins/`) into `~/.fpvsim/build` on every start;
this is incremental and takes about a second when nothing changed.

- **Stopping:** `Ctrl+C` in the MAVProxy terminal, or just close the terminal. The script shuts down
  Gazebo and ArduCopter itself. (MAVProxy 1.8's `exit` command is disabled by default.)
- **Logs:** `~/.fpvsim/logs/` (`gz.log`, `arducopter.log`, `build.log`). SITL state per preset
  (eeprom, dataflash `.BIN` flight logs): `~/.fpvsim/sitl-fpv`, `~/.fpvsim/sitl-iris`.
  Parameters stored in eeprom take precedence over the param files: use `--wipe` after editing them.
- **Ground station on Windows:** MAVProxy forwards MAVLink to the Windows host IP on UDP `14550`, so
  QGroundControl / Mission Planner pick up the vehicle automatically.
- For a manual shell with the same environment: `source scripts/env.sh`.

## FPV quad model

`models/fpv_quad` is a generic 5" freestyle quad: X frame, 225 mm, 650 g, 5.1x4.3" props on 6S,
~1.3 kgf static thrust per motor (thrust-to-weight ~8, hover at ~35 % rotor speed).

Flight physics come from our own Gazebo system, `plugins/FpvQuadDynamics.cc`, instead of the
LiftDrag-on-blades approach of the stock iris. That approach only works with slow rotors (the
physics step is 1 ms), which exaggerates climb and forward-flight effects several times over;
fine for a slow iris, wrong for an FPV quad. FpvQuadDynamics models per motor:

- ESC/motor response: first-order lag (20 ms up, 30 ms down) with an acceleration limit;
- thrust `k_T * w^2`, reduced as axial airflow approaches the prop's pitch speed, which limits
  climb rate and top speed (~140 km/h) realistically;
- yaw reaction from prop drag torque and from motor spin-up;
- rotor H-drag, airframe drag per body axis, light angular damping.

ArduPilotPlugin relays the motor outputs (control type `COMMAND`, throttle 0..1 per motor) and
keeps lock-step with SITL. All physical constants are in `models/fpv_quad/model.sdf`, ArduCopter
tuning is in `config/fpv_quad.parm` (rate PIDs, ACRO rates, air-mode, motor thrust curve).

Verified headless: 10 m takeoff in 8 s, stable hover, 30 deg attitude steps without overshoot,
10 m/s cruise at 19 deg pitch, 360 deg/s roll tracked within ~30 ms (one full roll costs ~4 m).

## Rendering

Rendering runs on the **CPU** (llvmpipe) by default. GPU rendering (Intel Arc via WSLg D3D12) is
opt-in: `FPVSIM_GPU=1 ./scripts/sim.sh`. **Caution:** on this laptop, running the Gazebo GUI with
D3D12 hard-froze Windows; do not enable it until the Intel graphics driver has been updated.

## Stages

1. ✅ Environment and launch scripts (stock iris in the `iris_runway` world)
2. ✅ 5" FPV quad model + ArduCopter parameters
3. FPV camera: pilot view window + ROS 2 `/fpv/image_raw`
4. RadioMaster TX12 transmitter (USB) → UDP → SITL
5. World with gates and targets for CV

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
./scripts/sim.sh                # FPV quad in fpv_field: FPV camera window + ArduCopter SITL + MAVProxy
./scripts/sim.sh --wipe         # same, after editing config/fpv_quad.parm (reloads default params)
./scripts/sim.sh --view gazebo  # Gazebo's 3D GUI instead of the FPV window (also: both, none)
./scripts/sim.sh --preset iris  # stock ArduPilot iris in iris_runway, for comparison
./scripts/sim.sh --help         # also: --world, --frame, --params, --headless, --no-console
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

## FPV view

With `--view fpv` (the default for the FPV quad) Gazebo runs without its GUI and
`tools/fpv_view.py` shows the drone's camera: 640x480 at 60 frames/s, ~110 deg horizontal FOV,
tilted up 30 deg, with a Betaflight-style OSD from a MAVLink stream MAVProxy forwards to UDP
14552: flight mode, armed state, a scrolling heading tape, artificial horizon, stick positions
(two boxes, Mode 2: throttle/yaw left, pitch/roll right; channels follow `RCMAP_*`), throttle
stick position, altitude, ground speed, and `RXLOSS` when the transmitter link is lost. The horizon line is projected through the camera model (FOV, 30 deg uptilt), so it
lies on the real horizon in the video; if you change the camera in `models/fpv_quad/model.sdf`,
pass `--cam-hfov`/`--cam-tilt` to `tools/fpv_view.py`. In this mode `sim.sh` raises MAVProxy's
telemetry rate from 4 to 20 Hz so the horizon moves smoothly.

Keys in the FPV window: `f` fullscreen, `o` OSD on/off, `s` screenshot (`~/.fpvsim/screenshots`),
`q`/`Esc` close the window (the simulation keeps running).

![FPV view with OSD](docs/img/stage3_fpv_view_osd.png)

## Flying with a transmitter

Tested with a RadioMaster TX12 (EdgeTX); any radio that works as a USB joystick will do.

```
radio --USB joystick--> tools/rc_bridge.py (Windows) --UDP :5510--> tools/rc_relay.py (WSL)
      --UDP :5501--> ArduCopter SITL RC input
```

1. Plug the radio in and choose **USB Joystick (HID)**. The flown model needs the switches in
   its mixer: `CH5` = SF (arm), `CH6` = SC (flight modes). The calibration tells you if not.
2. Once, on Windows (needs `pip install pygame`):
   `python tools\rc_bridge.py --calibrate`, then follow the prompts (sticks to the ends,
   switch positions). The result goes to `%USERPROFILE%\.fpvsim\rc_bridge.json`.
3. In WSL: `./scripts/sim.sh --wipe` (the FPV preset defaults to `--rc tx`).
4. On Windows: `python tools\rc_bridge.py`. It finds the WSL IP address itself and shows the
   channels it sends.

| Channel | Control | |
|---|---|---|
| 1-4 | roll, pitch, throttle, yaw | Mode 2 sticks, 1000..2000 us |
| 5 | SF | arm / disarm (`RC5_OPTION` 153); arming needs throttle down |
| 6 | SC | STABILIZE / ALT_HOLD / ACRO, in the positions chosen during calibration |

**Failsafe.** SITL keeps using the last RC packet forever, so `rc_relay.py` behaves like a
receiver: when the bridge goes silent for 0.3 s (stopped, crashed, radio unplugged, laptop
asleep) it sends throttle 950 us, ArduPilot's throttle failsafe lands the quad
(`FS_THR_ENABLE` 3) and the OSD shows `RXLOSS`. Without a running bridge the quad will not arm.

For scripted flights without a radio use `--rc mavproxy` (MAVProxy's RC, as before).

## Camera in ROS 2

In a second terminal, while the simulation runs:

```bash
./scripts/ros_bridge.sh                                     # gz -> ROS 2 Jazzy bridge
ros2 run rqt_image_view rqt_image_view /fpv/image_raw       # quick look
```

| ROS 2 topic | Type | Notes |
|---|---|---|
| `/fpv/image_raw` | `sensor_msgs/Image` | `rgb8`, 640x480, up to 60 Hz, stamped in sim time |
| `/fpv/camera_info` | `sensor_msgs/CameraInfo` | pinhole, fx = fy = 224, cx 320, cy 240, no distortion |
| `/clock` | `rosgraph_msgs/Clock` | for nodes with `use_sim_time:=true` |

The image `frame_id` is `fpv_quad/base_link/fpv_camera`, a Gazebo frame (x forward, z up), not a
ROS optical frame (z forward); rotate accordingly if you need 3D geometry. Image and camera info
topics are bridged lazily: nothing is copied until a ROS node subscribes.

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

Rendering runs on the **CPU** (llvmpipe) by default. That is enough for the FPV camera at
640x480 / 60 frames/s in real time as long as Gazebo's own 3D GUI is off (`--view fpv`); the GUI
renders the whole scene a second time. GPU rendering (Intel Arc via WSLg D3D12) is
opt-in: `FPVSIM_GPU=1 ./scripts/sim.sh`. **Caution:** on this laptop, running the Gazebo GUI with
D3D12 hard-froze Windows; do not enable it until the Intel graphics driver has been updated.

## Stages

1. ✅ Environment and launch scripts (stock iris in the `iris_runway` world)
2. ✅ 5" FPV quad model + ArduCopter parameters
3. ✅ FPV camera: pilot view window + ROS 2 `/fpv/image_raw`
4. ✅ RadioMaster TX12 transmitter (USB) → UDP → SITL, textured ground
5. World with gates and targets for CV

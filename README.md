# Pixel-lock

FPV simulator: Gazebo Harmonic + ArduCopter SITL in WSL (Ubuntu 24.04).

The story of how it was built (decisions, dead ends, measurements): [docs/devlog.md](docs/devlog.md).

## Requirements (inside WSL)

| Component | Location | Notes |
|---|---|---|
| Gazebo Harmonic, ROS 2 Jazzy | system packages | |
| ArduPilot **Copter-4.7.3** | `~/ardupilot` | `./waf configure --board sitl && ./waf copter` |
| ardupilot_gazebo plugin | `~/ardupilot_gazebo/build` | `GZ_VERSION=harmonic`, cmake + make |
| Python environment | `~/venvs/sim` | MAVProxy, pymavlink, empy 3.3.4, `opencv-contrib-python` 5.1 (CSRT needs the contrib build) |

All paths can be overridden with `ARDUPILOT_HOME`, `ARDUPILOT_GAZEBO_HOME`, `FPVSIM_VENV`,
`FPVSIM_STATE` (see `scripts/env.sh`). The project does not modify `~/.bashrc` or `~/.profile`.

## Running

```bash
cd /mnt/c/pixel-lock
./scripts/sim.sh                # FPV quad in fpv_field: FPV camera window + ArduCopter SITL + MAVProxy
./scripts/sim.sh --wipe         # same, after editing config/fpv_quad.parm (reloads default params)
./scripts/sim.sh --view gazebo  # Gazebo's 3D GUI instead of the FPV window (also: both, none)
./scripts/sim.sh --preset iris  # stock ArduPilot iris in iris_runway, for comparison
./scripts/sim.sh --cam 1280x720 # sharper FPV camera (default 640x480), see "FPV view"
./scripts/sim.sh --gpu --cam 1920x1080  # FPV camera rendered on the GPU (WSLg D3D12), see "FPV view"
./scripts/sim.sh --help         # also: --world, --frame, --params, --headless, --no-console
```

`sim.sh` builds the project's Gazebo plugins (`plugins/`) into `~/.fpvsim/build` on every start;
this is incremental and takes about a second when nothing changed.

- **Stopping:** `Ctrl+C` in the MAVProxy terminal, or just close the terminal. The script shuts down
  Gazebo, ArduCopter, MAVProxy with its console and map, the FPV view and the RC relay.
  (MAVProxy 1.8's `exit` command is disabled by default.)
- **Logs:** `~/.fpvsim/logs/` (`gz.log`, `arducopter.log`, `build.log`). SITL state per preset
  (eeprom, dataflash `.BIN` flight logs): `~/.fpvsim/sitl-fpv`, `~/.fpvsim/sitl-iris`.
  Parameters stored in eeprom take precedence over the param files: use `--wipe` after editing them.
- **Ground station on Windows:** MAVProxy forwards MAVLink to the Windows host IP on UDP `14550`, so
  QGroundControl / Mission Planner pick up the vehicle automatically.
- For a manual shell with the same environment: `source scripts/env.sh`.

## The world

`worlds/fpv_field.sdf`: a 4 km textured field with everything an FPV pilot or a CV experiment
might want. You start on the launch pad, facing north towards the race course.

![World map](docs/img/world_map.png)

![Twelve views of the world](docs/img/world_views.jpg)

| Area | What is there |
|---|---|
| Race course (north) | 8 numbered gates (1.6 m openings; a high gate at 5 m, a two-gate ladder, a hurdle), a slalom of 4 flags |
| Forest (west) | ~150 conifers and leafy trees, plus ~50 scattered over the field |
| Village (south-east) | houses with windows, gable roofs and chimneys along a lit street, fenced yards with sheds, a barn, a 30 m water tower, a three-storey block, a paved plaza with benches, a chapel with a bell tower, a bus stop on the main road |
| Roads (south) | an 840 m main road with markings, the village street, a power line with sagging wires along the road |
| Parking | parked cars, a truck and a van |
| Farm (south-west) | wheat, two ploughed fields and a meadow with round hay bales, dirt tracks, a farmyard (house, machine shed, 16 m silo, hay trailer, fence) |
| Pond | water with a sandy bank, reeds, a jetty and a rowing boat |
| Bando (south) | an abandoned three-storey concrete frame: holes through the floors, windows and doorways to fly through, graffiti, rebar, rubble, a burnt-out car |
| Industrial yard (north-east) | an open-ended 34 m hangar to fly through, three fuel tanks with pipes, barrels, a container yard (stacks of 1-3) with aisles and a 15 m gantry crane |
| Radio tower (north) | a 45 m red-and-white lattice tower with antennas, three guy wires to anchors 22 m out, a fenced base |
| Fly-through ring (east of the start) | a 6.7 m (inner diameter) orange-and-white ring on two legs, centre 4.7 m up, 60 m east of the pad, for autonomous flight tests |
| Bushes and rocks | ~380 bushes and ~140 rocks over the open field, for a sense of speed and height down low |
| Moving targets | two cars on the main road (43 and 32 km/h), an SUV doing figure eights in the field, a tractor round the ploughed field, a delivery van up and down the village street, pedestrians around the parking lot and the plaza |
| Fiducials | ArUco `DICT_4X4_50` id 7 pad (1.2 m) next to the start, upright ArUco id 3 board (1 m) facing the start, AprilTag `36h11` id 1 pad (2 m) on the village plaza |
| Horizon | a ring of low hills from 450 m to 1.8 km |

**The ring, for autonomous flights.** Centre (60, 0, 4.7) m in the Gazebo world frame (x east,
y north, z up, origin at the launch pad), axis along x, so it is flown through heading east or west;
inner radius 3.35 m, tube radius 0.27 m, collisions on the whole tube and the legs. In ArduPilot's
local frame (NED, origin at home = the pad) the centre is north 0, east 60, down -4.7. The numbers
live in `RING` in `tools/make_world.py`; change them there and regenerate to move the ring.

Trees, buildings, poles, wires, gates, parked vehicles, containers, the hangar, the bando, the ring,
hay bales, larger bushes and rocks have collisions (simple shapes), so you can crash into them; the
standing wheat does not. Moving targets are visual only (no collisions): the drone passes
through them. Everything is generated by `tools/make_world.py` (low-poly meshes, textures and
SDF, no external assets); edit the generator, not the generated `models/fpv_*` files, and run
`python tools/make_world.py` (in the simulator venv) to regenerate them and the map. The whole
world is ~57,000 triangles in a few dozen draw calls: the FPV camera stays at 60 frames/s on CPU
rendering (Gazebo ~2.5-2.7 cores at 640x480, measured from the pad, over the village and from
40 m with most of the world in view).

## FPV view

With `--view fpv` (the default for the FPV quad) Gazebo runs without its GUI and
`tools/fpv_view.py` shows the drone's camera: 640x480 at 60 frames/s, ~110 deg horizontal FOV,
tilted up 30 deg, with a Betaflight-style OSD from a MAVLink stream MAVProxy forwards to UDP
14552: flight mode, armed state (and, while disarmed, why it will not arm: `NOT READY` /
`ARM REFUSED` with ArduPilot's reason, `FLIP SF TO ARM`, `READY`), a scrolling heading tape,
artificial horizon, stick positions
(two boxes, Mode 2: throttle/yaw left, pitch/roll right; channels follow `RCMAP_*`), throttle
stick position, altitude, ground speed, and `RXLOSS` when the transmitter link is lost. The horizon line is projected through the camera model (FOV, 30 deg uptilt), so it
lies on the real horizon in the video; if you change the camera in `models/fpv_quad/model.sdf`,
pass `--cam-hfov`/`--cam-tilt` to `tools/fpv_view.py`. In this mode `sim.sh` raises MAVProxy's
telemetry rate from 4 to 20 Hz so the horizon moves smoothly.

**Camera resolution.** `sim.sh --cam WxH` renders the FPV camera at another resolution (a copy of the
quad model in `~/.fpvsim/override`, the repo stays unchanged). Measured on CPU rendering with the FPV
window, console and map:

| `--cam` | FPV window | Gazebo | Real-time factor |
|---|---|---|---|
| default 640x480 | 56-60 fps | ~2 cores | 1.0 |
| **1280x720** | 54-57 fps | ~3.3 cores | 1.0 |
| 1920x1080 | 39-47 fps | ~5 cores | stalls down to 0.2 every few seconds |

1280x720 is the sweet spot on CPU rendering; Full HD is not usable there.

**GPU rendering** (`sim.sh --gpu`): the FPV camera is rendered on the GPU through WSLg's D3D12
Mesa driver. Measured headless (camera only, no SITL) on an Intel Arc 140T with driver
32.0.101.9261: 640x480 58 fps, 1280x720 54 fps, 1920x1080 57 fps, real-time factor 1.0, Gazebo
~0.6-0.7 of a core. Caveats:

- Gazebo's default `ogre2` engine crashes inside the D3D12 driver (`libd3d12core.so`) when it
  reads camera frames back, so with `--gpu` the world runs with `ogre` (Ogre 1.x) for sensors
  (a copy of the world in `~/.fpvsim/override`).
- Gazebo segfaults in its orderly shutdown on D3D12, and WSL saves a ~600 MB crash dump to
  `%LOCALAPPDATA%\Temp\wsl-crashes` each time; `sim.sh` therefore stops Gazebo with SIGKILL in
  this mode (it has nothing to save).
- The Gazebo GUI is never put on the GPU: on this laptop it once hard-froze Windows. `--gpu` with
  `--view gazebo|both` is refused.
- Flat ground cover (roads, fields, aprons) and the grass are built from small tiles: one huge
  quad made the roads flicker against the grass with `--gpu`.
- Full flight sessions with `--gpu` (SITL, FPV window, transmitter) have been flown by the user. The tracker always works on the
frame scaled to 640 px wide (what it was validated on), whatever the camera resolution. The FPV
window opens with the camera's aspect ratio. The view logs its frame rate every 10 s to
`~/.fpvsim/logs/fpv_view.log`.

Keys in the FPV window: `f` fullscreen, `o` OSD on/off, `s` screenshot (`~/.fpvsim/screenshots`),
`r` restart the flight (see below), `q`/`Esc` close the window (the simulation keeps running).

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
| 5 | SF | arm / disarm (`RC5_OPTION` 153); arming needs throttle down and happens on the switch's transition only: if SF is already up, flip it down and up (the OSD says `FLIP SF TO ARM`) |
| 6 | SC | STABILIZE / ALT_HOLD / ACRO, in the positions chosen during calibration |
| 7 | SB | target tracking: OFF / AIM / TRACK (read by the FPV view, ignored by ArduPilot); add it to an existing calibration with `python tools\rc_bridge.py --calibrate track` |
| 11 | a slider | side of the square capture box in AIM (FPV view only); `python tools\rc_bridge.py --calibrate box` |

These are the channels the bridge **sends to SITL**; on the radio the controls can sit on any
channel, the calibration finds them. One limit: over USB, EdgeTX sends only channels 1-8 as analog
axes, channels 9-32 arrive as on/off buttons. Sticks, SC, SB and the slider need channels 1-8
(with SF on CH6, SC on CH7 and SB on CH8, CH5 is free for the slider); the two-position SF also
works on a button channel. The calibration says so if the slider ends up on a button channel.

**Failsafe.** SITL keeps using the last RC packet forever, so `rc_relay.py` behaves like a
receiver: when the bridge goes silent for 0.3 s (stopped, crashed, radio unplugged, laptop
asleep) it sends throttle 950 us, ArduPilot's throttle failsafe lands the quad
(`FS_THR_ENABLE` 3) and the OSD shows `RXLOSS`. Without a running bridge the quad will not arm.

For scripted flights without a radio use `--rc mavproxy` (MAVProxy's RC, as before).

## Target tracking

Switch **SB** (channel 7, `CH7 = SB` in the EdgeTX mixer), three positions:

1. **OFF**.
2. **AIM**: the capture box appears at the OSD crosshair (cyan corner brackets).
   Fit it around the target with the radio's **slider** (sent on channel 11; side 4-30 px on a
   log scale, finer at small sizes); without it `+` / `-` change the side (16 px by default). The
   fit matters: the tracker works best with a box tight around the target.
   Sizes are in the tracker's pixels (the frame scaled to 640 px wide).
3. **TRACK**: the box's content is captured and followed by the Vit+CSRT hybrid tracker from `cv/`
   (read `cv/AGENT_INSTRUCTIONS.md`: what it does, the evidence and its limits). Leaving TRACK
   stops it. In the air, TRACK also engages the pursuit autopilot, see "Autonomous pursuit".

A two-position SB calibration from before still works (OFF / TRACK, no AIM stage); redo it with
`python tools\rc_bridge.py --calibrate track` to get AIM. Key `t` starts/stops tracking without
the radio.

On the OSD: the box is green while VitTrack is confident, yellow while CSRT holds the target, red on
a re-initialisation; its confidence above it; a thin line from the crosshair to the target (the
aim offset); `TRACK` / `TRACK HOLD` and the time per update above the stick boxes. The tracker
runs in its own thread on every second camera frame (30 Hz), on the 640x480 frames it was tested
with.

**Evaluation against ground truth.** `tools/track_eval.py` records a clip with a fixed camera that
has the FPV camera's intrinsics and computes, for every frame, the exact box of a moving target
from its path (no hand labelling), then scores the trackers:

```bash
source scripts/env.sh
python tools/track_eval.py record --scenario suv      # suv | suv_close | road
python tools/track_eval.py run --scenario suv --video
```

| Scenario | Hybrid (40 px capture) | Vit alone | CSRT alone |
|---|---|---|---|
| `suv`: SUV doing figure eights 25-70 m away | 100 % locked, IoU 0.71 | 100 %, 0.71 | 100 %, 0.21 |
| `suv_close`: closer; the SUV leaves the image for ~7 s | **34 %**, 0.20 | 82 %, 0.47 | 34 %, 0.08 |
| `road`: car passing parked look-alikes and a pole | 100 %, 0.69 | 100 %, 0.69 | 100 %, 0.38 |

OpenCV 5.1, "locked" = box centre within the target's size of the true centre. While the target
stays in the image every tracker holds it. When it leaves, CSRT collapses to a degenerate box in
the image corner and the hybrid keeps re-initialising Vit there (116 times), so it never finds the
target again; Vit alone kept its box at the exit point and caught the target when it came back.
None of them reports "lost". VitTrack in OpenCV 5.1 is not the implementation the tracker was
validated with (4.10): boxes differ from the second frame on (by 0.7 px typically, completely in
the hard cases), CSRT is identical. See `docs/devlog.md` for the details.

## Autonomous pursuit

With the quad in the air, **SB in TRACK** captures what is under the crosshair *and* hands the
quad to the autopilot layer (`tools/autoflight.py`, maths in `tools/guidance.py`), which flies at
the target. `./scripts/sim.sh --wipe` once after pulling this (new ArduPilot parameters:
`GUID_OPTIONS` 8, `GUID_TIMEOUT`, `MOT_HOVER_LEARN` 0; the autopilot layer sets `GUID_OPTIONS`
itself if it is missing).

**How to fly it.** Arm and fly the quad towards the target with the crosshair on it. The camera
looks 30 deg above the nose, so a target at your own height sits on the crosshair only with the nose
~30 deg down (a fast dive); at a gentler pitch it is below the crosshair, and a tall target above
the horizon is easier to hit. Put SB in TRACK: the OSD shows `AUTO PURSUIT 8.0 m/s 39 m`
(speed, and the range when the target's size is known).

**Entering from a fast manual flight.** The quad keeps the attitude and speed it had at the moment
of the switch: ArduPilot resets its attitude target to *level* when it enters `GUIDED_NOGPS`, so the
first command goes out together with the mode change and is the pitch and roll you were flying, and
the velocity it wants starts at the one you had; from there everything fades into the autopilot's
own over about a second. A quad entered at 60 km/h in ACRO keeps flying at 60 km/h (the speed is
kept up to 20 m/s) and the target stays in view.

**What it does.** The tracker's box becomes a line of sight in the world (camera tilt and the
quad's attitude *at the moment the frame was taken* taken out), smoothed by an alpha-beta filter
that leaves out boxes jumping implausibly far from the prediction. Then, at 50 Hz, the *velocity
vector* is steered onto that line of sight, as a pilot flies at something:

- the **desired velocity** is horizontal `v * cos(elevation)` along the azimuth and vertical
  `horizontal speed * tan(elevation)`, so the flight path angle equals the line-of-sight angle
  whatever the speed; the speed `v` is 8 m/s, or the speed you entered at if that was faster (up to
  20 m/s, `--auto-speed-cap`), and drops while the target is off to the side (none beyond 60 deg);
- a **velocity controller** (P and I, with a drag feed-forward; the vertical axis has its own higher
  gains) turns the velocity error into an acceleration, the thrust vector that makes it
  (`T = a - g + drag`) gives the **roll, pitch and thrust**, and the yaw goes to the azimuth. The
  thrust field of `SET_ATTITUDE_TARGET` is real thrust (`GUID_OPTIONS` bit 3), normalised to the
  hover thrust: ArduPilot's own climb-rate loop (3 m/s, 1 m/s^2 here) is out of the picture, so
  nothing in the vertical channel is capped at a climb rate;
- the pitch is held inside a **window that keeps the whole box in the frame**: the camera looks 30 deg
  above the nose, so a target below the horizon is only visible while the nose is down; the
  tracker's box inflates and drifts near the frame's edge;
- with a known target size (`./scripts/sim.sh --target-size 7.8`, the ring's outer diameter) the
  range follows from the box width and the approach slows to 4 m/s for a target at or above the
  horizon (for a target 10 deg or more below it there is no slowing down: braking tilts the nose
  up and loses the picture). The autopilot **commits** when the box fills a fifth of the frame
  (about 12 m from the ring: the box is good to 0.1 deg there and 8-15 deg off a few metres
  later): it flies the rest on the last good line of sight (2 s at least, long enough for the range
  there was), then reports `AUTO DONE`. Without a size it commits at half the frame. A target that
  reaches the frame's edge or vanishes close by commits too.

**The autopilot follows the box you see.** It never judges the tracker's confidence: a box is used
unless it means nothing geometrically (degenerate, centred outside the frame, collapsed into the image
corner as CSRT does when the target leaves the view). So there is no "no target" refusal: after SB
enters TRACK it waits for the capture (a `TRACKER ERROR` on the OSD says if the tracker cannot start)
and flies at whatever box there is. When there is no box (the target left the view, a stalled
tracker) the quad **flies straight on**, on the last heading with the speed and pitch it had and its
altitude held (`AUTO NO BOX - STRAIGHT ON`), and picks the target up again by itself when a box is
back. After 5 s without one it hands control back (`--auto-lost-timeout SEC`, 0 = never).

**Control goes back to the pilot** (the vehicle is put in the mode the mode switch SC selects at
that moment) when SB leaves TRACK, when any stick moves (more than 150 us from where it was one
second after engagement: flipping SB and letting go of a sprung stick is not a takeover), when the
fly-through is done, and after the lost timeout above. If ArduPilot leaves `GUIDED_NOGPS` by itself
(a failsafe, or SC moved) the autopilot layer lets go and does not fight it.

**What it still refuses**, on the OSD for 3 s (SB must go out of TRACK and back to try again), is
only what cannot be flown: `AUTO: NOT ARMED`, `ON GROUND` (below 0.5 m and slower than 2 m/s: with
the quad landed, ArduPilot would read a climb command as a take-off), `NO LINK` (no telemetry) and
`RX LOSS` (ArduPilot's own failsafe is active). If the program dies mid-flight, ArduPilot's
`GUID_TIMEOUT` (0.5 s) levels the quad. `--no-auto` (to `tools/fpv_view.py`) tracks without ever
flying. Every command is logged to `~/.fpvsim/logs/autoflight.csv`.

**Tests.** `python tools/test_guidance.py` (63 unit tests, standard library only: the camera
geometry, derotation, quaternion, the pursuit, window and commit logic, the bumpless entry, the stick
hand-over, the tracker rules, and ten closed-loop flights on a point-mass quad with gravity, drag,
lags and a delayed velocity, including one with a hover thrust, drag and delay that are wrong).
`scripts/guide_eval.sh` starts the simulation headless and plays the pilot
(`tools/guide_eval.py`): take off, fly to a start point, dive at the fly-through ring with the
crosshair on it, flip SB, let go, score where the quad crossed the ring's plane:

```bash
./scripts/guide_eval.sh --source gt --name a                  # perfect tracker: the guidance alone
./scripts/guide_eval.sh --source tracker --name b             # the real FPV view and tracker
./scripts/guide_eval.sh --source gt --start-n 12 --start-alt 12 --name c   # 12 m off the axis, 12 m up
./scripts/guide_eval.sh --source gt --start-alt 40 --trigger-speed 6 --aim-px 60 --name h   # 40 m above the ring
./scripts/guide_eval.sh --source gt --entry althold --roll-stick 1580 --aim-px 80 --trigger-speed 6 --name s   # sliding sideways
./scripts/guide_eval.sh --source gt --event sticks --name d   # hand-over tests: sb_off sticks lost mode ground
./scripts/guide_eval.sh --source gt --blind 1.5 --name f      # the box vanishes for 1.5 s mid-approach
./scripts/guide_eval.sh --source gt --entry althold --name e  # enter from a manual mode at 11 m/s, nose 30 deg down
```

| Run (ring: 6.7 m hole, 3.1 m usable radius), final version | Crossed at | Speed there |
|---|---|---|
| perfect tracker: level / 25 m up / **40 m up** / sliding sideways at 2.3 m/s | 0.08 / 0.01 / **0.04** / 0.05 m | 3 / 9 / 17 / 6 m/s |
| real tracker: level / 12 m off, 12 m up / 10 m off, 3.5 m low | 0.54 / 0.38 / 0.74 m | 2-3 m/s |
| real tracker, manual entry, then SB out and back in | 0.26 m, second capture engages | 3 m/s |
| real tracker, **25 m up** | 5.3 m high (not through); an earlier run of the same: 1.1 m | 0.1 m/s |
| real tracker, **40 m up** | 2.6 m high (through, barely) | 1.8 m/s |

For the record, the first version (climb rate through ArduPilot's loop) crossed the ring **29.6 m
too high** from 40 m up. The real tracker is the weak link from above: seen from a steep angle the
ring's box inflates (twice its size 26 m out) and its centre drifts, so the elevation is read
8 deg too shallow; the commit then flies a shallow line and the quad runs out of speed short of
the ring. Level and offset approaches are fine. With a perfect tracker nothing of this shows.

Entering from a manual mode (`--entry althold`: the pilot holds a 30 deg nose-down dive at 11 m/s
with the pitch stick, then SB) is what a real flight looks like; the largest change of pitch from
the moment of the switch:

| | within 0.5 s | within 1 s | within 3 s |
|---|---|---|---|
| before the fix (the quad levelled itself) | 19.2 deg | 19.7 deg | 19.7 deg |
| now, perfect tracker | 2.9 deg | 6.6 deg | 8.3 deg |
| now, real tracker | 2.6 deg | 6.5 deg | 8.6 deg |

(the 6-8 deg after a second are the autopilot braking from the entry speed, smoothly)

![Pursuit of the ring](docs/img/autoflight_ring.jpg)

## Restarting a flight

Flipped over, stuck in a tree, or just want to start again: press **`r`** in the FPV window, or
run `python tools/reset_flight.py` in WSL. The quad is force-disarmed and put back on the launch
pad, level and at rest; `RESETTING` shows on the OSD until ArduPilot is ready to arm, about 2 s
later. Flip the arm switch (SF) to disarm and back to arm again: ArduPilot only arms on the
switch's transition. Gazebo, the FPV window, the RC bridge and MAVProxy keep running.

If ArduPilot were running a real EKF (`AHRS_EKF_TYPE` 2 or 3, see below), the reset also reboots
ArduPilot so the EKF starts clean on the pad; that takes ~25 s.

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
keeps lock-step with SITL.

**One IMU.** The quad has a single IMU, like most FPV flight controllers (`SIM_IMU_COUNT 1`).
With SITL's default two IMUs ArduPilot refuses to arm until both agree for 10 s (accels, then
gyros: ~20 s after boot and again after every crash); with one it is ready about 2 s after boot.

**State estimation.** ArduPilot here flies on the simulator's true attitude and position
(`AHRS_EKF_TYPE` 10), not on its EKF3 estimate: the plugin configuration (taken from ArduPilot's
stock Gazebo iris) sets `no_time_sync`, and ArduPilot's JSON backend then selects the simulated
AHRS because the EKF could diverge without time sync. EKF3 still runs in the background. Fine for
piloting and camera work; not representative for experiments on state estimation. All physical constants are in `models/fpv_quad/model.sdf`, ArduCopter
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
5. ✅ World: race course, forest, village, roads and power line, parking, moving targets, fiducials
6. ✅ Target tracking from the OSD (switch SB), evaluated against simulator ground truth
7. ✅ Autonomous pursuit of the tracked target (SB in TRACK), scored on the fly-through ring

# Pixel-lock devlog

Building an FPV drone simulator on Gazebo Harmonic + ArduCopter SITL inside WSL2, step by step.
This log records what we did, what broke, how we found out why, and the reasoning behind each
decision: raw material for a write-up. Newest stage at the bottom.

Goals of the simulator:

- **Manual FPV piloting**: fly with a real transmitter (RadioMaster TX12 over USB) from an FPV view.
- **Computer vision**: get the FPV camera stream into ROS 2 / OpenCV to develop detection and
  tracking.

---

## Stage 0: Environment audit and a fresh ArduPilot (2026-12-21)

### Starting point

The machine: a Windows 11 laptop (16 cores, 15 GB RAM visible to WSL, Intel Arc 140T integrated
GPU) with WSL2 running Ubuntu 24.04. Already installed: Gazebo Harmonic (gz-sim 8.16), ROS 2 Jazzy
with `ros_gz_bridge`/`ros_gz_image`, and an existing ArduPilot checkout (a work branch based on
Plane 4.5.7).

Two findings from the audit shaped everything after it:

- **Rendering silently ran on the CPU.** `glxinfo -B` reported `llvmpipe`. The Arc GPU is
  reachable through WSLg's D3D12 Mesa driver, but only with `GALLIUM_DRIVER=d3d12`; with it,
  `glxinfo` reported `D3D12 (Intel(R) Arc(TM) 140T GPU)` and OpenGL 4.6. For a simulator whose
  point is a camera image, this looked like the first thing to fix. (Stage 1 shows why it wasn't.)
- **The ardupilot_gazebo plugin was missing.** This is the official bridge between Gazebo
  Harmonic and ArduPilot SITL (JSON over UDP, lock-step).

### Choosing the flight stack

Options considered for the "flight controller" in the loop:

| Option | For | Against |
|---|---|---|
| **ArduPilot SITL** (chosen) | Already on the machine; official Gazebo Harmonic plugin; MAVLink, ACRO/STABILIZE/GUIDED modes; scriptable with pymavlink | Not the firmware most FPV pilots fly |
| Betaflight SITL | The "real" FPV feel in acro | No ready Gazebo integration (we'd write the UDP bridge), no MAVLink for automation |
| PX4 SITL | First-class Gazebo Harmonic support | Not installed; another toolchain to build |

ArduPilot won on "fastest path to something flying" plus MAVLink scripting, which we use heavily
for automated flight tests.

### A fresh ArduPilot instead of the work checkout

We first tried to build ArduCopter SITL inside the existing checkout. It was configured for a
flight controller board (`CubeOrange`), so the plan was to back up the waf configuration, build
for `sitl` and restore. The build failed, and rather than debug a work branch we decided to start
clean: delete the old checkout (after verifying every commit existed on a remote) and clone the
latest stable Copter.

- `ArduCopter-stable` pointed to **Copter-4.7.3**; shallow clone with submodules
  (`--depth 1 --recurse-submodules --shallow-submodules`), 1.4 GB.
- Built with `./waf configure --board sitl && ./waf copter` in about a minute, using a dedicated
  Python venv (`~/venvs/sim`: MAVProxy, pymavlink, `empy==3.3.4`).
- `ardupilot_gazebo` built from `main` with `GZ_VERSION=harmonic`. It talks to SITL over UDP, so it
  does not depend on the ArduPilot version.

### Smoke test and first gotchas

Headless Gazebo with the stock `iris_runway` world plus `arducopter --model JSON`: SITL reached
"ArduPilot Ready", EKF3 aligned, GPS detected. Two things worth knowing:

- SITL prints `No JSON sensor message received, resending servos` at startup and shutdown. It is
  normal: it just means Gazebo isn't answering *yet* (or anymore).
- `gz sim` and `arducopter` **ignore SIGTERM** from `timeout`. Our test processes kept running after
  their timeouts; they had to be killed by PID. Foreshadowing for stage 1.

---

## Stage 1: One-command launch, and a frozen laptop (2026-12-21)

### Goal

`scripts/sim.sh`: start Gazebo, ArduCopter SITL and MAVProxy with one command, and stop all of it
cleanly. Without touching `~/.bashrc`/`~/.profile` (the user's work ArduPilot must keep working).

### What we built

- `scripts/env.sh`: paths (ArduPilot, plugin, venv, state dir `~/.fpvsim`), Gazebo resource and
  plugin paths, venv activation. Every path overridable by an environment variable.
- `scripts/sim.sh`: starts `gz sim`, waits for the world's `/clock` topic, then runs
  `sim_vehicle.py -v ArduCopter --model JSON -N`. Two details:
  - it calls `sim_vehicle.py` by full path, because `~/.profile` put *another* ArduPilot checkout
    first in `PATH`;
  - `-N` (no rebuild) matters: without it `sim_vehicle.py` reconfigures and rebuilds on every start.
- `.gitattributes` with `eol=lf`: git on Windows had `core.autocrlf=true`, which would have
  checked out the shell scripts with CRLF and broken them in bash. (The README turned out to be
  UTF-16; git treated it as binary. Converted to UTF-8.)

### The GPU detour

First launch with the GUI and `GALLIUM_DRIVER=d3d12`: SITL never came up, MAVProxy reported
`link 1 down`. The Gazebo log explained why:

```
D3D12: Removing Device.
glx: failed to create drisw screen
X Error of failed request:  GLXBadFBConfig
Escalating to SIGKILL on [Gazebo Sim GUI]
```

The GUI process crashed on OpenGL context creation, and the `gz sim` launcher then killed the
physics server too. ArduPilot SITL in lock-step waits for sensor data from Gazebo, so it simply
stalled.

The driver itself looked fine (`glxinfo`/`eglinfo` showed OpenGL 4.6 Core on the Arc), so we ran a
series of short GUI experiments with different settings. In the middle of them **the laptop froze
completely**, and only a hard reboot helped. Windows logged nothing except "the system has rebooted
without cleanly shutting down".

What happened, as far as we can tell: `D3D12: Removing Device` means the GPU device was lost; the
same Arc GPU drives the Windows desktop; and two Gazebo instances from the experiments had leaked
(see the next section) and kept rendering. A device loss from inside WSL took the whole machine
down.

Decisions:

- **CPU rendering by default.** `env.sh` unsets `GALLIUM_DRIVER`; GPU rendering is opt-in with
  `FPVSIM_GPU=1` and documented as dangerous until the Intel driver (May 2026,
  32.0.101.8801) is updated.
- **No automated GPU experiments.** One instance at a time, with the user's OK, and a check that
  everything exited.

### Making cleanup actually work

The leaked processes during the GPU experiments were a real bug, and `sim.sh` had the same
weaknesses. Three separate problems:

1. **`gz sim` escapes process-group kills.** The launcher (a Ruby script) forks the server and the
   GUI and calls `setpgid(0, 0)` in each child, so `kill -- -$PGID` never reaches them. Fix: start
   Gazebo with `setsid` and clean up by *session* (`pkill -s $SID`), which `setpgid` doesn't change.
   Also give the launcher time: on SIGINT it stops its children itself, waiting up to 5 s each
   before escalating to SIGKILL. Our first version sent KILL after 3 s, orphaning them.
2. **Cleanup died on a closed terminal.** When the terminal (or tmux session) goes away, the trap's
   `echo "stopping Gazebo..."` fails with EIO, and under `set -e` the script exits right there,
   before killing anything. Fix: `set +e` inside the cleanup function and silence its output.
3. **The vehicle binary outlived `sim_vehicle.py`.** `sim_vehicle.py` starts ArduCopter in an extra
   xterm or tmux window and later finds its processes through a `SIM_VEHICLE_SESSION` environment
   variable, which a new tmux window doesn't inherit. Fix: `SITL_RITW_TERMINAL` pointing to a
   tiny wrapper (`scripts/sitl_bg.sh`) that runs ArduCopter in the background with output to
   `~/.fpvsim/logs/arducopter.log`. No extra window, and `sim_vehicle.py` can clean it up. Plus a
   fallback `pkill` on the exact binary path, so other SITL instances on the machine are safe.

Verified with a headless test for each way of stopping: closing the terminal and Ctrl+C both leave
nothing behind within 0-1 s. (MAVProxy 1.8's `exit` command does nothing by default; it needs the
`requireexit` setting. Ctrl+C is the way out.)

### Results (CPU rendering, stock iris)

| Check | Result |
|---|---|
| Renderer | llvmpipe (CPU) |
| Real-time factor | 1.0 (0.55-0.65 during the first seconds) |
| iris gimbal camera | ~9 frames/s |
| GUIDED takeoff to 5 m | 7.9 s, level hover, 31 % throttle |
| LAND | landed and disarmed in 20 s |

9 frames/s is enough for CV experiments, not for flying FPV by eye. Revisit after the GPU driver
update.

### Notes for the article

- Screenshot: Gazebo GUI with the iris on the runway.
- The "GPU froze my laptop" story is a good hook: WSLg + D3D12 + a shared GPU is a sharp edge.
- The `setpgid` / session-kill detail is a nice small war story for anyone scripting Gazebo.

---

## Stage 2: A 5" FPV quad with its own flight physics (2026-12-21)

### Goal

Replace the stock iris (1.5 kg, slow, a photography platform) with a generic 5" freestyle quad and
ArduCopter parameters for it, verified by automated flight tests.

Target airframe: X frame, 225 mm motor-to-motor, 650 g all-up, 5.1x4.3" props on ~1950 KV / 6S.
That means about 33,400 rpm (3500 rad/s) and ~1.3 kgf static thrust per motor: thrust-to-weight
around 8, hover at ~35 % rotor speed (12.5 % of max thrust).

### Why not copy the iris

The iris model makes thrust by attaching Gazebo's `LiftDrag` system to each rotor blade and
actually spinning the rotor joints. To keep that stable at a 1 ms physics step, the rotors spin
slowly (838 rad/s) and the blades are oversized to compensate. Scaling that to a 5" quad keeps the
same compromise: the blade's centre of pressure moves at ~38 m/s instead of ~155 m/s on a real
prop. Everything that depends on airflow relative to blade speed is then exaggerated about four
times:

- climb: inflow from above reduces the blade's angle of attack. At 5 m/s climb, the model loses
  ~45 % of its thrust, and vertical speed tops out around 10 m/s (real 5" quads punch out at 30+);
- forward flight: the advancing/retreating blade asymmetry becomes huge. At 20 m/s it is roughly
  38 ± 20 m/s at the blade, so lift differs by a factor of ~10 between the two sides.

Fine for an iris cruising at 5 m/s, wrong for an FPV quad at 30 m/s.

Second candidate: Gazebo's built-in `MulticopterMotorModel` (the PX4 motor model: thrust ∝ ω²,
motor time constants, rotor drag). Two problems: it takes all motors in one `gz.msgs.Actuators`
message, while ArduPilotPlugin publishes one `gz.msgs.Double` per channel, so it would need a
bridge plugin anyway; and it has no thrust loss with airspeed, so the simulated top speed would be
unrealistic.

### FpvQuadDynamics

So we wrote a small Gazebo system, `plugins/FpvQuadDynamics.cc` (~260 lines of C++). Per motor,
every physics step:

- **ESC/motor response**: first-order lag towards `throttle * 3500 rad/s` (20 ms up, 30 ms down)
  with an angular acceleration limit standing in for the motor's torque limit;
- **thrust** `k_T * ω²`, scaled by `1 - v_axial / v_pitch`, where `v_pitch` is the prop's pitch
  speed (4.3" pitch × rev/s). A common first-order model of dynamic thrust: it limits climb
  rate and top speed in a believable way (~140 km/h);
- **yaw reaction** from prop drag torque (`k_Q * thrust`) and from spinning the motor up
  (`J_rotor * dω/dt`), the effect that makes yaw snappy on real FPV quads;
- **rotor H-drag** against in-plane airflow; **airframe drag** `½ρ·CdA·v|v|` per body axis.

All forces go to the base link (centre of mass at its origin). The rotor joints only spin for
visuals, at ω/20.

Wiring it to ArduPilot: ArduPilotPlugin's `COMMAND` control type publishes each channel's
normalized throttle (PWM 1000..2000 → 0..1) on a gz-transport topic, and our system subscribes
to it. Both live in the same process and our system is loaded after ArduPilotPlugin, so it
applies the current step's command, at worst the previous one (1 ms), and lock-step with SITL is
preserved. One quirk:
ArduPilotPlugin refuses to run unless every control names an existing joint, even for `COMMAND`
controls that never touch it. Another reason to keep visual rotor joints.

The plugin is built out of the repo (`~/.fpvsim/build/plugins`) by `scripts/build_plugins.sh`,
which `sim.sh` runs on every start (incremental, ~1 s).

### Numbers behind the model

- `k_T = 12.75 N / 3500² = 1.04e-6 N/(rad/s)²`. Hover: ω = 1238 rad/s, 35 % of max, so
  `MOT_THST_HOVER = 0.125`.
- Rotor speed is linear in throttle and thrust quadratic in rotor speed, so the thrust curve is
  purely quadratic: `MOT_THST_EXPO = 1.0`, which lets ArduPilot linearize it exactly.
- Body drag: CdA of 0.010 / 0.012 / 0.025 m² (front / side / top). Predicted pitch for 10 m/s
  cruise: ~18°.
- Rate PID starting point from the control authority instead of guessing: a full roll output gives
  ±0.5 of max thrust per motor in ArduPilot's X mixer, i.e. 4 × 0.5 × 12.75 N × 0.0795 m = 2.0 N·m,
  or ~1270 rad/s² with I_xx = 0.0016 kg·m². For a ~50 rad/s rate loop with 20 ms motors that gives
  `ATC_RAT_RLL_P ≈ 0.04`. Real 5" ArduPilot tunes sit around 0.03-0.06, a good sanity check.

ArduPilot 4.7 renamed some parameters that most tutorials still use: `ANGLE_MAX` is now
`ATC_ANGLE_MAX`, and `ATC_ACCEL_R_MAX` (centidegrees/s²) is now `ATC_ACC_R_MAX` (degrees/s²).
We checked every name against the 4.7.3 source before writing `config/fpv_quad.parm`.

### Launch presets

`sim.sh` now defaults to the FPV quad in a new light world (`worlds/fpv_field.sdf`: grass, launch
pad, four coloured reference poles, no shadows for CPU rendering). `--preset iris` keeps the stock
setup for comparison. Each preset gets its own SITL state directory, because parameters stored in
SITL's eeprom override the param files, and mixing two airframes' parameters is a silent trap.

### Results (headless, automated via pymavlink)

| Check | Result |
|---|---|
| Takeoff to 10 m (GUIDED) | 8.3 s, hover attitude noise < 0.01° (noise-free SITL sensors) |
| Hover thrust | 12.5 % of max, as designed |
| 30° roll / pitch attitude step | ~250 ms (10-90 %), no overshoot |
| 90° yaw step | ~500 ms, 4 % overshoot |
| 10 m/s cruise | 19.1° pitch (predicted ~18°) |
| 360°/s roll, 1 s (a flip) | actual rate follows the target with ~27 ms lag, ±3 %; ~4 m height loss; level within 0.07° afterwards |

### A measurement artifact that looked like a tuning problem

The first flip test reported "90 % of 360°/s after 416 ms", sluggish for a quad with this much
authority. Turning off ArduPilot's angular acceleration limit (`ATC_ACC_R_MAX = 0`) changed
nothing, to the millisecond. That was the clue: the test, not the drone, was the problem.

- Despite `SET_MESSAGE_INTERVAL` asking for 200 Hz, the `ATTITUDE` telemetry arrived through
  MAVProxy at about **4 Hz**. The "rise time" was just the sampling grid.
- The onboard dataflash log logs `RATE` at only 10 Hz by default. With `ATTITUDE_FAST` added to
  `LOG_BITMASK` (180223), `RATE` is logged at the 400 Hz loop rate, and the picture was clear: the
  actual roll rate tracks the desired one about 27 ms behind (the motor time constant), and the
  controller output stays around 3 % of its range.
- What limits the *desired* rate is input shaping: in 4.7 a zero acceleration limit falls back to
  1800°/s², which is also the top of the documented range. So the two runs really were identical.

Lesson: measure control loops from the onboard log at loop rate, never from telemetry. Fast
logging is now on in `fpv_quad.parm`.

Open question for stage 4: the 1800°/s² ceiling means ~0.3 s to reach 600°/s on full stick. A
Betaflight quad feels snappier. The physics model has plenty of headroom; whether to go above the
documented range is a decision to make with sticks in hand.

### Gotcha: the invisible Gazebo window

When the user first ran `sim.sh` themselves, MAVProxy's console and map appeared, but the Gazebo
window didn't. The GUI was running fine. `xwininfo -root -tree` showed the window mapped and
viewable, but at absolute coordinates around (-32730, -32709): WSLg had placed it off-screen.
(MAVProxy's wx windows go through Wayland directly, while Gazebo is forced onto XWayland, which is
why only Gazebo was affected.) Picking it from the taskbar and pressing Win+↑ brought it back.

### Notes for the article

- Screenshot: the FPV quad on the launch pad (red front props show the heading).
- Plot from the dataflash log: desired vs actual roll rate during the flip (RATE.RDes / RATE.R at
  400 Hz). Shows both the 27 ms tracking lag and the 1800°/s² ramp.
- Diagram: ArduPilot SITL → JSON/UDP → ArduPilotPlugin → per-motor throttle → FpvQuadDynamics →
  forces on the base link.
- Short explainer: why slow-spinning simulated rotors distort fast flight (blade speed vs airspeed).

---

## Stage 3: FPV camera, pilot view and ROS 2 (2026-12-21)

### Goal

A camera on the quad that serves two consumers: a pilot looking at a window (low latency, an OSD
like in goggles) and computer vision code in ROS 2.

### The camera

- **Pinhole, not wide-angle.** Real FPV cameras see 120-155 degrees through a fisheye lens.
  Gazebo has a `wideanglecamera` sensor, but it renders a cube map (six views) per frame, six
  times the cost, and we render on the CPU. A pinhole camera with 110 deg horizontal FOV
  (`horizontal_fov` 1.92 rad) is a reasonable compromise; lens distortion can come later.
- 640x480 (4:3 like most FPV cameras), 60 Hz, mounted at the front of the frame and tilted up 30
  deg like a freestyle build. In level hover that puts the horizon in the lower third of the
  image, as it should.
- The front props were in view as solid red bars at the image edges (real props are a blur).
  Rotor visuals now carry `visibility_flags` 2 and the camera a `visibility_mask` without that
  bit, so the FPV camera ignores them while Gazebo's GUI still shows them.

### 60 frames/s on the CPU

The stock iris gimbal camera ran at ~9 frames/s in stage 1, so we expected to fight for frame
rate. Instead, the FPV camera delivered **60 frames/s at a real-time factor of 1.0**, on the
ground and in flight, with Gazebo running without its GUI. Two differences from stage 1: Gazebo's
own 3D view was not rendering the scene a second time, and `fpv_field` is a light world (no
shadows, a few primitives) compared with `iris_runway`. We did not isolate which of the two
matters more; both are now defaults.

That made the architecture decision easy: for flying, run Gazebo headless and show only the FPV
camera.

### Pilot view: our own viewer

Options for showing the camera:

| Option | Against |
|---|---|
| Gazebo GUI `ImageDisplay` plugin | Brings the Qt GUI along; no OSD |
| ROS 2 `rqt_image_view` | Adds the ROS bridge hop for the pilot; no OSD |
| **Own viewer on gz-transport** (chosen) | ~200 lines of Python |

`tools/fpv_view.py` subscribes to the gz image topic through the gz-transport Python bindings
(`python3-gz-transport13`; the simulator venv already includes system site-packages, so OpenCV,
pymavlink and the bindings live together), and draws the frame with OpenCV. The OSD comes from a
MAVLink stream that MAVProxy forwards to UDP 14552: flight mode, armed state, battery voltage,
heading, roll and pitch, throttle, altitude and ground speed, drawn at window resolution so text
stays sharp when the window is resized. `f` toggles fullscreen, `s` saves a screenshot.

The OSD went through two quick iterations after the user looked at it in flight. The first
version had a frame counter and a flight timer; those went, heading and roll/pitch numbers came
in. Then the numbers were replaced by an **artificial horizon**.

The horizon is not drawn the Betaflight way (a line rotated around the screen centre). Our
camera is tilted up 30 deg, so a centred line would float 30 deg above the real horizon. Instead
the viewer projects the true horizon through the camera model: it expresses world "up" in camera
axes from roll, pitch and the uptilt, and draws the image line where viewing rays are level
(`a(u - cx)/f + b(v - cy)/f + c = 0`, f from the 110 deg FOV). In level hover that line lands on
y = 240 + 224 tan 30 = 369 px, exactly where the horizon is in the video. Holding roll 25 deg
and pitch -10 deg at 15 m, the drawn line runs parallel to the visible horizon and about 2-3 deg
above the edge of the ground plane. That gap is expected: the line is the true horizon, while the
visible edge is the end of a 1000 m plane, 1.7 deg below it from 15 m (the remainder is telemetry
latency).

A third round made it look more like Betaflight: the `HDG` number became a **heading tape**
(scrolling ticks every 10 deg, labels every 30 deg with N/E/S/W, the current value boxed under a
pointer), the armed indicator went away, and two **stick boxes** appeared at the bottom centre:
throttle/yaw on the left, pitch/roll on the right (Mode 2), from `RC_CHANNELS`. The viewer asks
the vehicle for `RCMAP_*` so the boxes stay right if channels get remapped, and flips the pitch
channel, where ArduPilot's low PWM means stick forward. The tape is driven by the ATTITUDE yaw
(propagated like roll and pitch), not by `VFR_HUD.heading`, which is a whole number of degrees
at 20 Hz and made the tape step. Checked in flight with MAVLink RC overrides: heading 047 with N
and E on either side, the dots where the overridden channels put them.

Attitude needs a decent update rate. MAVProxy requests telemetry at only 4 Hz by default (the
same limit that fooled the stage 2 flip test), so in FPV view mode `sim.sh` passes
`--mavproxy-args=--streamrate=20`. Video runs at 60 frames/s, so between ATTITUDE packets the
viewer propagates roll and pitch with the reported body rates (Euler kinematics, at most 100 ms
ahead); otherwise the line would visibly step during fast rolls.

`sim.sh` gained `--view fpv | gazebo | both | none`. The FPV preset defaults to `fpv` (headless
Gazebo + viewer), the iris preset to `gazebo`. The viewer is stopped together with everything
else.

### ROS 2 bridge

`scripts/ros_bridge.sh` runs `ros_gz_bridge` with a YAML config (`config/ros_gz_bridge.yaml`):
`/fpv/image_raw`, `/fpv/camera_info` and `/clock`. Image topics are lazy, so the bridge costs
nothing until a ROS node subscribes. Measured with a Python (rclpy) subscriber:

| Check | Result |
|---|---|
| `/fpv/image_raw` | rgb8 640x480, 44 Hz received by the Python test node (60 Hz published) |
| Frame age vs `/clock` | median 4 ms, p95 5 ms |
| `camera_info` | fx = fy = 224 (= 320 / tan(55 deg)), cx 320, cy 240 |

One gotcha: the image `frame_id` (`fpv_quad/base_link/fpv_camera`) is a Gazebo frame, x forward.
ROS vision code that does 3D geometry expects an optical frame (z forward); that rotation is not
published yet.

### Another cleanup bug

After stopping `ros_bridge.sh` with SIGTERM, `parameter_bridge` kept running: `ros2 run` is a
Python wrapper that does not forward SIGTERM to the process it starts. The script now `exec`s the
bridge binary directly (`$(ros2 pkg prefix ros_gz_bridge)/lib/ros_gz_bridge/parameter_bridge`).

### Results

- FPV window on screen at 61-62 frames/s with OSD; `sim.sh` starts and stops it cleanly.
- Headless camera: 60 frames/s, RTF 1.0, in flight as well.

### Open issue: a featureless ground

At 8 m the ground is a uniform green plane. A pilot judges speed and height from texture flowing
under the quad, and CV needs features to track. Flying with sticks (stage 4) will be hard without
it. It belongs to the world (stage 5), but may need to come earlier.

### Notes for the article

- `docs/img/stage3_fpv_view_osd.png`: FPV view with OSD in flight.
- Before/after pair: camera frame with props in the corners vs with the visibility mask.
- The "9 fps vs 60 fps" contrast: what CPU rendering can do when you stop rendering things nobody
  looks at.

---

## Stage 4: Flying with a real transmitter (2026-12-21)

### Goal

Fly the simulated quad with a RadioMaster TX12 (EdgeTX) plugged into the laptop over USB:
sticks for roll/pitch/throttle/yaw, switch SF to arm, three-position switch SC for flight modes
(STABILIZE / ALT_HOLD / ACRO).

### First, a ground worth flying over

Stage 3 ended with a uniform green plane: no sense of speed or height from the FPV view. Before
touching the radio we gave the world a textured ground:

- `tools/make_ground_texture.py` generates it procedurally (no third-party assets, no license
  questions). Noise made by filtering white noise in the frequency domain is periodic by
  construction, so the texture tiles seamlessly. Three scales: dry and bare patches over
  several metres, grass clumps at decimetres, blade-level grain. One 1024 px tile covers
  25 x 25 m (~2.4 cm per pixel).
- The first version was too subtle (a nearly uniform green with specks); doubling the
  large-scale contrast made patches readable from 6 m.
- `models/fpv_ground`: a 4 km x 4 km quad mesh (OBJ) whose UVs run 0..160, so the tile repeats
  every 25 m, plus a plain collision plane. The camera's far clip went from 400 to 1500 m so the
  ground reaches almost to the horizon. Still 60 frames/s on CPU rendering.

### The RC chain

```
TX12 --USB joystick--> tools/rc_bridge.py (Windows) --UDP :5510--> tools/rc_relay.py (WSL)
     --UDP 127.0.0.1:5501--> ArduCopter SITL RC input
```

- **Reading the radio on Windows.** In USB joystick mode EdgeTX exposes 8 axes (the model's
  mixer channels 1-8). pygame sees it; the bridge sets SDL's "background joystick events" hint so
  it keeps reading while the FPV window has focus. Curiosity: the radio calls itself
  "RM TX16S Joystick"; EdgeTX uses one USB name for several RadioMaster models.
- **Calibration wizard.** The user did not know the channel order, so `rc_bridge.py --calibrate`
  asks to hold each stick at both ends and each switch in each position, finds the axis that
  moved most, and stores axis, direction and end values in `%USERPROFILE%\.fpvsim\rc_bridge.json`.
  If a switch does not move any axis, it explains how to add `CH5 = SF`, `CH6 = SC` to the
  EdgeTX mixer.
- **Getting into WSL.** WSL2 in NAT mode gets a new IP address on every boot. The bridge asks
  `wsl.exe hostname -I` and sends there; Windows-to-WSL UDP needs no firewall changes (the relay
  saw packets from 172.23.240.1, the Windows side of the NAT).
- **SITL's RC input** (read from `AP_RCProtocol_UDP.cpp` in 4.7.3): a datagram of 8 or 16
  `uint16` PWM values on UDP 5501, consumed at 50 Hz. MAVProxy normally sends its own RC values to
  the same port (`--sitl 127.0.0.1:5501`); two senders would fight, so with the radio
  `sim_vehicle.py` runs with `--no-rcin`. `sim.sh --rc tx | mavproxy` picks the source: `tx` for
  flying, `mavproxy` for scripted tests.

### A receiver needs a failsafe

Reading the same source file showed that SITL **never times out** its UDP RC input: it keeps
feeding the last packet forever. A crashed bridge, an unplugged radio or a sleeping laptop would
leave the quad flying on frozen sticks. A real receiver handles this with a failsafe, so we
added one: `tools/rc_relay.py` sits in front of SITL's port, forwards packets, and after 0.3 s of
silence sends what a receiver in failsafe would, throttle 950 us and everything else centred.
ArduPilot's throttle failsafe (`FS_THR_VALUE` 975, `FS_THR_ENABLE` 3 = always land) does the
rest, and the OSD shows `RXLOSS`. Side effect, intended: with no bridge running, the quad refuses
to arm ("Radio failsafe on"), exactly like a real quad with its radio off.

### ArduPilot settings for the switches

- `RC5_OPTION 153` (arm/disarm): below 1200 us disarms, above 1800 us arms; arming needs low
  throttle.
- `FLTMODE_CH 6`. The stock SITL `copter.parm` puts the mode switch on channel 5 (our arm
  switch) with an unrelated set of modes (CIRCLE, LAND, RTL, AUTO, LOITER, STABILIZE), so both
  had to be overridden. The bridge sends 1000 / 1500 / 2000 us for SC; ArduPilot's mode bands
  (< 1231, ..., >= 1750) put those into FLTMODE1 / 4 / 6, and the neighbouring slots get the same
  modes so slightly-off values still land right.

### Automated check, before the user touched the sticks

A script played the transmitter through the relay with the same packets as the bridge:

| Step | Result |
|---|---|
| No bridge | relay in failsafe (ch3 = 950); arming refused: "Radio failsafe on" |
| Bridge up, SF to arm | armed, STABILIZE |
| Throttle 70 % for 2.5 s in STABILIZE | climbed to 35 m (T/W 8 is no joke) |
| SC middle: ALT_HOLD, mid throttle | altitude held, 39.6 m -> 39.6 m |
| SC down: ACRO, 40 % roll stick for 0.5 s | 187 deg/s peak (expected ~180 from rate 600 / expo 0.3); 91 deg of roll kept after centring, as ACRO should |
| Back to ALT_HOLD | levelled to 0.2 deg |
| Bridge stopped | failsafe after 0.3 s, LAND, disarmed |

### First flight with the real radio, and a throttle surprise

Calibration worked first time and the user flew all three modes. One complaint: at mid stick the
OSD showed about 16 % throttle, not the expected ~50 %. The calibration was fine (throttle on axis
2, -1..+1 mapped to 1000..2000 us). The flight log explained the rest:

| Throttle stick | Thrust out (CTUN.ThO) |
|---|---|
| 30-40 % | 4.6 % |
| 40-50 % | 9.4 % |
| 50-60 % | 15 % |
| 70-80 % | 45 % |
| 90-100 % | 85 % |

ArduPilot shapes the pilot's throttle with `out = in(1 - e) + e * in^3`, where
`e = (0.5 - thr_mid) / 0.375` and `thr_mid` is the hover thrust, so that mid stick means hover.
Our quad hovers at 12.5 % thrust, which makes `e = 1`: a pure cube. Half the stick travel did
almost nothing. Two fixes, both chosen by the user:

- **OSD `THR` shows the stick position** (as Betaflight does), not ArduPilot's output thrust.
- **`ACRO_THR_MID 0.22`** (ACRO uses it instead of the hover thrust when set): hover moves to
  ~35 % stick and the curve becomes close to Betaflight's, where the stick sets motor speed and
  thrust grows with its square (35 % -> 12.5 %, 50 % -> 22 % vs 25 % in Betaflight, 75 % -> 51 %
  vs 56 %). STABILIZE and ALT_HOLD keep ArduPilot's "mid stick = hover / hold altitude".

After a restart with the new parameters the user confirmed it flies as expected.

### An incident: the test that killed the pilot's session

To verify the new throttle curve, an automated test started a second simulation while the user
was flying their own. The test's relay could not bind its port, and worse, `sim.sh`'s cleanup
killed ArduCopter by binary path, which also matched the user's instance: their simulation lost
its vehicle mid-session (and the test overwrote shared logs and wiped the shared SITL state).

Fixes:

- `sim.sh` refuses to start while the simulation's ports (5501, 5510, 5760, 9002) are in use,
  and lists who holds them.
- Cleanup kills only its own ArduCopter: same SITL directory and same terminal session (the
  vehicle is no longer a descendant of `sim.sh`, because the launcher that started it exits).
- Process rule for the tools: check for a running simulation before any test, ask instead of
  starting a second one.

The guard itself then shipped with a bug: `busy=$(ss ... | grep ...)` under
`set -euo pipefail` makes the whole script exit silently whenever grep finds nothing, i.e.
whenever everything is fine. `|| true` inside the substitution fixed it; both cases are now
checked (free ports: continues; a port taken: refuses with a message).

### OSD tweak

The battery voltage (a constant 12.6 V from SITL's battery model) gave way to the armed state in
the top-right corner: `DISARMED` in white, `ARMED` in red.

### Open

- The 1800 deg/s² input shaping ceiling from stage 2 did not come up in the first flights; it
  stays a tuning knob for later.

### Notes for the article

- The RC chain diagram, and the "SITL never times out its RC input" finding with the relay as
  the fix: a good example of reading the source instead of trusting a happy path.
- Throttle curve table from the log, before/after `ACRO_THR_MID`; a plot of thrust vs stick for
  ArduPilot (cube), ArduPilot with `ACRO_THR_MID 0.22`, and Betaflight.
- Screenshots to take in the next flight (key `s` in the FPV window): the new OSD with
  `ARMED` and the textured ground at low altitude.
- The incident is worth telling honestly: a helper process killing the pilot's session is
  exactly the kind of failure people hit when automating around a human in the loop.

---

## Stage 5: A world worth flying in (2026-12-21)

### Goal

Fill the empty field with everything at once: a race course for the pilot, obstacles and scenery
(forest, village, power line), targets for computer vision (parked and moving vehicles, a
pedestrian, fiducial markers), and a horizon.

![World map](img/world_map.png)

### Approach: generate it

Hand-placing hundreds of objects in SDF does not scale, and pulling models from online
libraries brings licences, inconsistent styles and heavy meshes into a CPU-rendered scene. So the
whole world comes from one script, `tools/make_world.py` (~900 lines):

- **A tiny mesh builder**: boxes, cylinders between two points, cones, low-poly ellipsoids,
  gable roofs, double-sided polygons; flat normals for a clean low-poly look; written out as
  OBJ + MTL.
- **Textures drawn with OpenCV**: facades with windows (plaster, brick, concrete, barn planks),
  roof tiles and corrugated metal, asphalt with lane markings, a parking lot with bays, gate
  number panels, ArUco and AprilTag images (`cv2.aruco`).
- **One static model per area, one mesh per material**: the course, the forest (200 trees) or
  the whole village are each a handful of draw calls. The entire world is ~27,000 triangles.
- **Collisions as simple primitives**: tree trunks and crowns as cylinders, walls and roofs as
  boxes, every wire segment as a thin cylinder. Flying into a tree or a power line ends the flight.
- **Deterministic**: fixed seed, so regenerating produces the same files, and the layout lives in
  a few constants at the top (gate list, area rectangles).
- It also draws the top-down map above, from the same layout data.

### Moving targets

A second small Gazebo system, `plugins/PathFollower.cc` (~100 lines), moves a model along a
closed polyline at constant speed, facing the direction of travel, by commanding its world pose
every step. The generator writes the paths: a road loop with rounded U-turns for two cars
(12 and 9 m/s), a lemniscate for an SUV in the field (7 m/s), and a loop around the parking lot
for a pedestrian (1.4 m/s). They are kinematic and have no collisions: targets for tracking,
not obstacles.

### Checking it without flying: a photo world

Before involving the drone, a test world with the same content and seven static cameras (course,
forest, village, parking, markers, hills, the SUV) rendered one frame each, Gazebo only, no SITL.
That made the review quick and caught real problems:

- **The fiducials had to be checked by a detector, not by eye.** OBJ texture coordinates and image
  rows are easy to get mirrored, and a mirrored ArUco does not decode. Running
  `cv2.aruco.ArucoDetector` on the rendered frame returned ids 7 (ground pad) and 3 (upright
  board): orientation correct.
- The SUV was green on green grass; for a CV target it became black.
- Generator bugs found by reading before running: hill polygons wound clockwise (normals pointing
  down), the hurdle bar 7.5 cm too high, and window rows not aligned with floors (a sliver of the
  next window row at the top of every wall).

### Small rendering details

- Roads are raised 7-9 cm and the camera's near clip moved from 0.02 to 0.05 m: with a 1500 m far
  clip, depth precision far away is coarse, and flat decals right on the ground would flicker.
- Ogre2 warned that the FPV camera's visibility mask (`0xFFFFFFFD`, used to hide the props) set two
  bits the backend reserves; `0x3FFFFFFD` does the same without the warning.

### Results: flying the tour

A GUIDED tour (headless, with the quad) over the course, the forest edge, the village, the
parking lot and back:

| Stop | Camera | Real-time factor |
|---|---|---|
| Course, 6 m | 57 frames/s | 1.00 |
| Forest edge, 12 m | 60 frames/s | 1.00 |
| Village, 15 m | 60 frames/s | 1.00 |
| Parking, 12 m | 60 frames/s | 1.00 |
| Home, 8 m | 60 frames/s | 1.00 |

The fuller world cost essentially nothing on CPU rendering. Moving targets confirmed moving
(the red car covered ~32 m between two pose queries, the pedestrian walked at ~1.4 m/s).

After the stage 4 incident, every automated test now starts by checking for a running simulation
and refuses to start if the user's own session is up.

### Notes for the article

- The world map (`docs/img/world_map.png`) as the opening picture of the "world" section.
- A strip of the seven photo-world views; FPV screenshots from the course and over the village.
- "Generate, don't place": a few hundred lines of Python for a consistent, licence-free,
  CPU-friendly world, and why one mesh per material matters for llvmpipe.
- The detector-as-test trick for fiducials.

---

## Restarting a flight, and what ArduPilot actually flies on (2026-12-21)

### Goal

A quick way to start over after a crash (or any time): the quad back on the launch pad without
restarting the simulation. Key `r` in the FPV window, or `tools/reset_flight.py`.

### First design: disarm, teleport, reboot

- Force-disarm through MAVLink (`MAV_CMD_COMPONENT_ARM_DISARM` with the 21196 "force" value).
- `FpvQuadDynamics` remembers the pose it was spawned at and listens on `/model/fpv_quad/reset`:
  for 50 physics steps it commands that pose, zero linear and angular velocity and stopped motors.
- Reboot ArduPilot (`MAV_CMD_PREFLIGHT_REBOOT_SHUTDOWN`), so that its EKF, which could not explain
  a jump in position and an upside-down quad suddenly level, starts clean on the pad. In SITL a
  reboot is an `execv` of the same binary, and the source shows it deliberately drops the wipe flag
  ("don't wipe params on reboot"), so parameters survive.
- The OSD shows `RESETTING` until ArduPilot reports ready to arm.

### A bug the first test did not catch

The first test reset the quad mid-air and after a simulated crash, then printed "take-off after
reset OK". It printed that unconditionally. Reading the numbers: after the reset the quad rose to
7 cm, not 5 m. ArduPilot was commanding 47 % on the motors and the motor topic carried it, so the
forces were there, but the quad did not move.

Cause: `Link::SetLinearVelocity` / `SetAngularVelocity`. The API docs say a velocity command applies
"for the current time step", but it is a component on the link and the physics system keeps
applying it every step until it is removed. The reset pinned the quad at zero velocity forever.
Removing `LinearVelocityCmd` / `AngularVelocityCmd` after the hold fixed it, and the test now
checks the altitude instead of announcing success.

### Why 25 seconds?

The reset worked but took ~25 s until ArduPilot was ready again. Timestamping ArduPilot's messages
during a reboot:

| t | Event |
|---|---|
| 2 s | ArduPilot restarted |
| 5 s | "ArduPilot Ready" |
| 8 s | EKF3 tilt and yaw alignment |
| 12 s | GPS detected (after probing baud rates) |
| 23 s | EKF3 origin set: exactly 10 s after GPS |
| 27 s | ready to arm |

The 10 s are hard-coded in EKF3 (`calcGpsGoodToAlign`: "continuous period of 10s without fail
required"); disabling the EKF's GPS checks (`EK3_GPS_CHECK 0`) gained only 2 s.

### The surprise: ArduPilot was not flying on its EKF

To see whether the reboot was needed at all, the same reset ran without it, logging ArduPilot's
attitude and position estimate against the truth. The estimate followed the teleport instantly:
within 0.5 s it read level at the pad, even straight from upside down. A real EKF cannot do
that. The parameter list explained it: `AHRS_EKF_TYPE = 10`, the simulator's true state.

Nothing in our parameter files sets that, and ArduPilot's default is 3 (EKF3). The source did:
ArduPilot's JSON backend switches the default to 10 when the simulator says it does not provide
time sync, with the comment "otherwise EKF is likely to diverge". And the `ArduPilotPlugin`
block in our model, copied from ArduPilot's stock Gazebo iris, sets `<no_time_sync>1`. So every
flight so far, the iris included, ran its controllers on ground truth, with EKF3 running in the
background.

For piloting and camera work this makes no difference. For anything involving state estimation
(GPS loss, visual positioning, sensor noise) it would, and it is now written in the README.

### Final design

The reset reads `AHRS_EKF_TYPE`. With the simulator's state (10) it skips the reboot: ready to arm
in **2 s**. With a real EKF it reboots as before (~25 s). Both paths were tested end to end (mid-air
via the script, upside-down crash via the viewer's code path, then a take-off to 5 m each time).

### Open question

Switch to a real EKF3 (`no_time_sync 0`, `AHRS_EKF_TYPE 3`) and see whether it stays converged
with this Gazebo setup: more realistic, at the price of a slower reset.

### Notes for the article

- "Docs say one step, code says forever": the velocity-command component.
- "A test that prints OK is not a test."
- The AHRS finding is worth a paragraph of its own: a default inherited from an example
  configuration silently changes what the autopilot flies on.

---

## Arming: from 24 seconds to 2, and telling the pilot why (2026-12-22)

### The complaint

"Arming takes very long." The user's own telemetry log (`mav.tlog`) told the story:

- ArduPilot booted with SF already in the ARM position; it only arms on the switch's transition, so
  nothing happened, and nothing said so.
- The first flips were refused with "Accels inconsistent", later "Gyros inconsistent"; ready to arm
  came ~22 s after boot.
- After crashes: "Arm: Leaning" (quad on its side), more "inconsistent", once "Check mag field".
- All of it only in the MAVProxy console, never in the FPV window: the pilot was flipping blind.

### Measuring instead of guessing

A probe booted SITL from scratch per variant and asked for fresh reasons every 2 s
(`MAV_CMD_RUN_PREARM_CHECKS`; ArduPilot otherwise repeats them only every 30 s):

| Variant | Ready to arm | Notes |
|---|---|---|
| as was | 22.8 s | accels inconsistent until ~10 s, gyros until ~20 s |
| `INS_USE2/3 0`, no compass | 22.8 s | no change: unused IMUs still count for the consistency check |
| skip INS arming checks | 2.2 s | but also armed **upside down**: "Leaning" lives in the same check group |
| skip INS + GPS checks | 2.2 s | GPS was never the gate for ACRO / STABILIZE / ALT_HOLD |
| no compass | 2.2 s, arm refused | removing the compass breaks arming; it stays |
| `SIM_IMU_COUNT 1` | never | "3D Accel calibration needed" |
| **`SIM_IMU_COUNT 1` + neutral IMU-2 calibration** | **~2 s** | "Leaning" still refused; re-arm 0.4 s after a crash + reset |

The 22 s came from `AP_Arming::ins_accels_consistent` / `ins_gyros_consistent`: with more than one
IMU, accels must agree for 10 s, and only then does the 10 s gyro window start. Two windows in a
row, restarted by every hard landing. With one IMU the check does not apply.

Getting one IMU took a detour: `SIM_IMU_COUNT 1` alone failed with "3D Accel calibration needed",
and `INS_ENABLE_MASK 1` failed the same way. Reading `accel_calibrated_ok_all()` explained it: an
IMU that is not present must not have calibration values, and SITL's stock `copter.parm` gives IMU 2
offsets of 0.001 and scales of 1.001. Resetting those to neutral fixed it. A single IMU is also
simply what a 5" FPV flight controller has.

The user had approved "one IMU and no compass"; the measurements kept the compass, because without
it ArduPilot refused to arm and it costs nothing here (ArduPilot flies on the simulator's state).

### Telling the pilot

While disarmed the OSD now shows, under `DISARMED`, what Betaflight calls arming-disabled flags:
`NOT READY` with ArduPilot's pre-arm reason, `ARM REFUSED` with the reason of a failed attempt,
`FLIP SF TO ARM` when ready but SF has been up for more than a second, or `READY`. Two details:

- "Leaning" is checked only when arming, not in the pre-arm checks, so the ready flag stays set
  while the quad lies on its side; the first version wiped the reason as soon as the flag said
  "ready". Arm-time refusals are now kept for 5 s.
- MAVProxy starts the telemetry streams only after downloading all ~1370 parameters (~15 s), so
  the viewer requests `SYS_STATUS` itself as soon as it sees the autopilot.

Tested on a live SITL through the viewer's own telemetry code: quad tilted 80 deg and SF flipped:
`ARM REFUSED: Leaning`; after `r`, with SF still up: `FLIP SF TO ARM`; SF down: `READY`.

### Notes for the article

- The probe table above; "the obvious fix (disable the checks) also let it arm upside down".
- Reading `accel_calibrated_ok_all()` as the turning point.

---

## Stage 6: Target tracking from the OSD (2026-12-22)

### Goal

The operator points the OSD crosshair at an object and flips a switch (SB); computer vision then
follows the object and the OSD draws a box around it. The CV part existed already: a Vit+CSRT
hybrid tracker (OpenCV's VitTrack network plus the CSRT correlation filter, with a rule that
restarts Vit on CSRT's position when Vit's confidence stays low), delivered with an honest
instructions file (`cv/AGENT_INSTRUCTIONS.md`) listing what was and was not verified.

### Integration

- **Model provenance.** The ONNX file's SHA-256 matches the LFS pointer of the official OpenCV Zoo
  file on Hugging Face, byte for byte.
- **OpenCV.** CSRT only exists in `opencv-contrib-python`. The tracker was validated on 4.10; the user
  chose to stay on 5.x, so the simulator venv went from `opencv-python` 5.1 to
  `opencv-contrib-python` 5.1 (the two must not be installed together).
- **Switch.** SB on channel 7 (EdgeTX mixer `CH7 = SB`), learnt by `rc_bridge.py --calibrate track`
  without redoing the whole calibration. Two positions, as the user chose: off, and capture a
  fixed 40x40 px square at the crosshair. Only transitions count, so SB already in TRACK when the
  view starts captures nothing. ArduPilot ignores the channel.
- **Threading and rate.** `tools/target_tracker.py` runs the tracker in its own thread on every
  second camera frame (30 Hz). The hybrid counts frames (3 low-confidence frames before a restart,
  an 8-frame cooldown), so it gets a constant rate rather than "whenever it is free".
- **OSD.** Box colour by tracker state (green Vit, yellow CSRT hold, red re-init), confidence, a line
  from the crosshair to the target centre: the pixel offset a "pixel lock" guidance loop would
  steer on later.

Live test with the real FPV view: hovering 40 m north of the water tower, SB to TRACK captured the
tank (confidence 0.90), a 20 deg yaw moved the tower across the image and the box followed (0.87),
SB to OFF removed it. 11-18 ms per update next to Gazebo on the CPU.

### Ground truth for free

The tracker's own evidence was 127 hand-labelled frames from two clips (±10-15 px). A simulator
can do better: the moving targets follow known paths, so `tools/track_eval.py` records a clip
with a fixed camera that has the FPV camera's intrinsics, recomputes the target's pose at each
frame's sim time exactly as `PathFollower` does, and projects the corners of its mesh bounds into
the image. Overlaying those boxes on the frames showed them tight on the target, near and far,
including when it is half out of the image. Three scenarios:

| Scenario | Hybrid (40 px capture) | Vit alone | CSRT alone |
|---|---|---|---|
| `suv`: SUV doing figure eights 25-70 m away (18-58 px) | 807/807 locked, IoU 0.71 | 807/807, 0.71 | 807/807, 0.21 |
| `suv_close`: closer, leaves the image for ~7 s | **259/752**, 0.20 | 620/752, 0.47 | 259/752, 0.08 |
| `road`: red car passes parked look-alikes (one red) and a power pole | 141/141, 0.69 | 141/141, 0.69 | 141/141, 0.38 |

("Locked" as in the instructions: box centre within the target's size of the true centre.)

### What the numbers say

- While the target stays in the image, everything holds it here, look-alikes and the pole included.
  The hybrid's box equals Vit's (it is Vit's box while Vit is confident), and Vit alone is ~5x
  cheaper (1.8 vs 9 ms).
- `suv_close` reproduced a failure family the instructions warn about, through a different door.
  When the SUV drives out of the image, CSRT collapses to a degenerate `(0, 0, 12, 12)` box in the
  corner; the hybrid's rule then restarts Vit there every 8 frames (116 restarts), and when the SUV
  comes back the hybrid sits in the corner for good. Vit alone, never restarted, kept its box at the
  exit point and caught the SUV when it re-entered on the same side. None of the trackers reports
  the target as lost.
- Candidate fixes, not done yet: treat a degenerate or edge-clamped CSRT box as "no opinion" instead
  of a restart target; a "LOST" state on the OSD after a run of restarts.

### OpenCV 5.1 is not OpenCV 4.10

The same frames through an isolated 4.10.0.84 venv (`~/.fpvsim/venv-cv410`), compared box by box:

| | Identical boxes | Centre difference |
|---|---|---|
| CSRT | all frames, all scenarios | 0 |
| Vit | from the 2nd frame on, almost none | median 0.7-2 px; up to 680 px where they diverge |

In `suv_close` Vit alone holds the SUV 37.6 % of the time on 4.10 and 100 % on 5.1 (tight start);
Vit also runs ~2x faster on 5.1. So VitTrack changed between the versions, consistent with the
instructions' note about a scale computation change after 4.10. On these clips 5.1 is not worse,
but the tracker's published numbers were measured on a different implementation and do not carry
over as they are.

### Notes for the article

- "Ground truth for free": a simulator turns the most expensive part of tracker evaluation (hand
  labelling) into a projection, and makes version comparisons frame-exact.
- The live strip (capture, follow through a yaw, release) and the `suv_close` failure as a short video
  (`track_eval.py run --video` writes one, ground truth in white).
- The 4.10 vs 5.1 table: "the same API name is not the same tracker".

### Follow-ups after the first flights with tracking (2026-12-22)

**A three-position switch.** The user wanted an aiming step before tracking starts: SB now has OFF /
AIM / TRACK (1000 / 1500 / 2000 us; `rc_bridge.py --calibrate track` learns the three positions,
an old two-position calibration keeps working without AIM). In AIM the OSD shows the capture box
at the crosshair as cyan corner brackets with its size; `+` / `-` resize it, because how tightly the
box fits the target is what the tracker is most sensitive to. TRACK captures exactly that box.

**"It feels like less than 30 fps."** Measured before changing anything, in a session like the
user's (FPV window, MAVProxy console and map, hovering, tracking on and off):

- WSL used 17 % (30 % with tracking) of its 16 CPUs; RTF 1.0; camera 60 frames/s; the FPV view drew
  56-60 frames/s at ~1 ms per frame. On the Windows side the WSLg RDP client (`msrdc`) used ~0.8 core.
- So neither the simulation nor the viewer was short of CPU, and GPU rendering (which froze the
  laptop in stage 1, same driver still installed) would not have helped: it would only offload
  Gazebo's ~2 cores.

The user suspected the 640x480 camera and asked to try Full HD. A resolution sweep (`sim.sh --cam`,
a copy of the quad model with another image size placed first on the resource path):

| Camera | FPV window | Gazebo | RTF |
|---|---|---|---|
| 640x480 | 56-60 fps | ~2 cores | 1.0 |
| 1280x720 | 54-57 fps | ~3.3 cores | 1.0 |
| 1920x1080 | 39-47 fps | ~5 cores | stalls to 0.17-0.31 |

Full HD on llvmpipe produces exactly the stutter the user described (the simulation nearly stops
every few seconds, and the Python side cannot take 6 MB frames at 60 Hz). 1280x720 doubles the
detail at almost the same smoothness. The tracker keeps working on frames scaled to 640 px wide,
the width it was validated on.

Open: if 720p still does not feel smooth, the remaining suspect is the path from WSL to the screen
(WSLg is an RDP session); a viewer running natively on Windows would take it out of the loop.

**The jitter was the window, not the drone.** The user then pinned it down: the whole FPV picture
shook by 1-5 px all the time. Two candidates, checked separately:

- The camera: hovering (GUIDED and ALT_HOLD with centred sticks), phase correlation between
  consecutive FPV frames gave a median shift of 0.01 px (max 0.05 px). The quad is rock steady.
- The window: the viewer drew each frame at the window's image size, asked for on every frame.
  That size depends on the image just shown: a 1175x661 rect gives a 1175x660 image (keeping the
  aspect ratio), after which the rect reads 1175x660, then 1173x660, and back. A replay of that
  loop changed the image size on 260 of 260 frames, so every frame was rescaled slightly
  differently and everything, OSD included, jittered. The viewer now follows only real resizes
  (more than 4 px, held for 5 frames): 0 size changes in the same replay.

**Leftover MAVProxy processes.** The jitter test also listed nine MAVProxy processes left over from
earlier test sessions: MAVProxy's console and map are separate processes and survive both Ctrl+C and
a closed terminal, keeping MAVProxy itself alive. Worse, the ones from `--rc mavproxy` runs were
started with `--sitl 127.0.0.1:5501` and could reconnect to the next simulation and send their own
RC values into the port the radio uses. `sim.sh` now also stops everything of its run started in
its SITL directory from its terminal session (ArduCopter, `sim_vehicle.py`, MAVProxy and children);
with console and map open, closing the terminal and Ctrl+C both leave nothing behind within ~1 s.

**Sizing the capture box with the radio.** The user put two sliders on channels 11 and 12 to size
the AIM box. They arrived on Windows as buttons, not as positions: over USB, EdgeTX's joystick
exposes channels 1-8 as analog axes and channels 9-32 as 24 on/off buttons (`axes=8 buttons=24`
in the very first probe). With sticks, SF, SC and SB already on axes, only one axis was free.
The bridge now reads axes and buttons as one input vector, so any control may sit on either and the
calibration finds it; a slider found on a button is refused with an explanation. That lets the
two-position SF move to a button channel and free an analog one. The sliders are sent to SITL on
channels 11 (width) and 12 (height) and mapped to 16-240 px on a log scale (mid slider ~62 px,
fine steps at the small sizes targets usually have). Live check: AIM with the sliders at 1800/1300
showed a 140x36 box, adjusting them fitted it to the water tower's tank, TRACK captured exactly that
box (0.88) and followed it through a 15 deg yaw.

The user then simplified it: a square box and **one** slider for its side. The bridge calibrates a
single slider and sends it on channel 11 (an old two-slider calibration keeps working through its
width slider); the FPV view makes the AIM box square. With one slider no channel has to be freed:
it fits on the one analog channel left (CH5), SF stays where it is.

**A 4-30 px capture box.** The user narrowed the slider's range to 4-30 px (log scale, mid ~11 px;
`+` / `-` now step by 2 px from a 16 px default). A 4 px box looked risky: VitTrack builds its
template from a crop twice the box (8x8 px) upscaled to 128x128. On the `suv` clip it held anyway:

| Operator box | Hybrid | Vit alone | CSRT alone |
|---|---|---|---|
| 4 px | 807/807, IoU 0.72 | 792/807, IoU 0.72 | 807/807, IoU 0.04 |
| 8 px | 807/807, IoU 0.71 | 807/807, IoU 0.71 | 807/807, IoU 0.14 |
| 16 px | 807/807, IoU 0.61 | 807/807, IoU 0.61 | 807/807, IoU 0.26 |
| 30 px | 807/807, IoU 0.77 | 807/807, IoU 0.77 | 807/807, IoU 0.28 |

VitTrack grows the box to the target's real size by itself (IoU 0.72 from a 4 px start), while CSRT
keeps the size it was given. Caveat: a plain grass background without look-alikes; small boxes on
cluttered backgrounds are untested.

## GPU rendering for the FPV camera (2026-12-22)

### Why look at the GPU again

On CPU rendering (llvmpipe) Gazebo spends ~2 cores on a 640x480 camera, ~3.3 on 1280x720 and ~5 on
1920x1080, where the simulation stalls to a real-time factor of 0.2 every few seconds. The first
GPU attempt (stage 1) hard-froze the laptop, so this time it went step by step, each risky step
only after the user's go-ahead.

### Steps

1. **Driver first.** The Intel Arc 140T still had 32.0.101.8801, the driver of the freeze. The user
   updated to 32.0.101.9261 (Dec 2026) and rebooted.
2. **Read-only checks.** `glxinfo` and `eglinfo -p surfaceless` with `GALLIUM_DRIVER=d3d12` both
   report `D3D12 (Intel(R) Arc(TM) Graphics)`, OpenGL 4.6; without the variable, llvmpipe.
3. **One headless Gazebo server, camera only, ~30 s, cleanup verified.** With the default `ogre2`
   engine the GPU was used (`GL_RENDERER = D3D12 (Intel(R) Arc(TM) Graphics)` in `ogre2.log`), but
   after ~9 s the server segfaulted inside `libd3d12core.so`, in
   `Ogre::GL3PlusAsyncTextureTicket::downloadFromGpu`: reading the rendered frame back to the CPU.
   The rest of the system was fine. Similar ogre2 + D3D12 crashes on WSLg are known upstream
   (gz-rendering #852, gz-sim #2029, #3335); the workaround there is Ogre 1.x.
4. **Ogre 1.x for sensors** (`<render_engine>ogre</render_engine>`): correct frames (textures,
   trees, gates, the ArUco board), no crash while running.

| Camera | CPU (llvmpipe) | GPU (Arc, Ogre 1.x) |
|---|---|---|
| 640x480 | 60 fps, ~2 cores | 57.7 fps, ~0.6 core |
| 1280x720 | ~55 fps, ~3.3 cores | 53.5 fps (60 in sim time), ~0.6 core |
| 1920x1080 | 39-47 fps, ~5 cores, RTF stalls to 0.2 | 56.7 fps, ~0.7 core, RTF 1.0 |

### A 600 MB surprise

On D3D12, Gazebo still segfaults in its orderly shutdown (after SIGINT). Harmless for the run, but
WSL's crash collector (`/proc/sys/kernel/core_pattern` = `|/wsl-capture-crash ...`) saved a full
~600 MB dump to `%LOCALAPPDATA%\Temp\wsl-crashes` every time: 3.8 GB after a few tests. `ulimit -c`
does not stop it (tested with a deliberately crashed `sleep`, both `0` and the kernel's special
value `1`). The fix is to skip the shutdown: with `--gpu`, `sim.sh` stops Gazebo with SIGKILL,
which never dumps core, and the server has nothing to save.

### What `sim.sh --gpu` does

- `GALLIUM_DRIVER=d3d12`, and a copy of the world with `ogre` as the sensors' render engine in
  `~/.fpvsim/override` (the repo's world is unchanged).
- Refuses `--view gazebo|both`: the GPU is only for the server-side camera, never the GUI that
  froze the machine.
- SIGKILL for Gazebo at the end, as above.

Not done yet: a full flight session with `--gpu` (SITL, FPV window, RC, tracking), and checking
that the rotor visibility mask still hides the propellers from the camera under Ogre 1.x.

### Notes for the article

- The table above, and the stack trace ending in `libd3d12core.so` as the "it renders, then dies"
  moment.
- The crash-dump folder growing by 600 MB per test.

## More to fly through: farm, bando, industrial yard, tower (2026-12-29)

### Goal

The user asked for a more detailed world with new objects. The field between the areas was empty
grass, and the south-west and north-east were blank.

### What was added (all in `tools/make_world.py`, still no external assets)

- **Farm** (south-west): wheat as a 0.9 m block without collision (you skim through it), two
  ploughed fields with furrows in different directions, a meadow with round hay bales, dirt
  tracks with wheel ruts, a farmyard with a house, a machine shed, a 16 m silo, a hay trailer and
  a post-and-rail fence. A **tractor** drives round the ploughed field on the tracks.
- **Pond**: water, a sandy bank, reeds (left clear at the jetty), a jetty and a rowing boat.
- **Bando**: an abandoned three-storey concrete frame, the classic FPV freestyle spot. Holes
  through both floors to fly up through, windows and doorways, half a roof, columns with rebar
  sticking out, graffiti drawn with OpenCV, rubble and a burnt-out car. Slabs and walls got
  bottom faces (`Mesh.box(bottom=True)`): until now every box skipped its underside because it was
  never seen.
- **Industrial yard** (north-east): a corrugated half-cylinder hangar open at both ends (collision
  as 14 rotated boxes along the arch, so `collision_xml` learned roll/pitch), fuel tanks with
  pipes, barrels (some knocked over), a container yard with stacks of 1-3 containers in seven
  colours with aisles to fly along, and a 15 m gantry crane with a trolley and a hook over the
  cross aisle.
- **Radio tower** (north): 45 m triangular lattice in red and white sections, panel antennas, a
  dish, a beacon mast, three guy wires to concrete anchors 22 m out (thin, with collisions: a
  classic FPV hazard), a fenced base and an equipment hut.
- **Village details**: fenced yards with a gate gap at each door, garden sheds, chimneys, street
  lamps with arms over the street, a bus stop at the junction, a paved plaza with benches and
  lamps around the AprilTag pad, a chapel with a bell tower. A **delivery van** drives up and down
  the street keeping right, a **second pedestrian** walks round the plaza.
- **Bushes and rocks**: ~380 bushes and ~140 rocks over the open field, so speed and height read
  better at low altitude; larger ones have collisions.

The village keeps its old layout: the new details draw from their own random stream, and the
original calls to the village's generator happen in the same order. The scattered trees did move,
because the new areas are now excluded from where they may grow.

### Checks

- All models and the world pass `gz sdf -k`.
- Twelve fixed cameras rendered on CPU in one headless run (farm, farmyard, pond, bando outside
  and inside, hangar, containers, tower, village street, plaza, start looking north and south):
  everything where it should be, no new warnings in the Gazebo log, RTF 1.0.
- Camera rate on CPU, 640x480 at 60 Hz, one server per pose, world without the quad:

| Pose | Camera | Gazebo |
|---|---|---|
| 5 m above the pad, looking north (the pose of the earlier measurements) | 60 fps (sim time) | ~2.5 cores |
| 40 m up, most of the world in view | 60 fps | ~2.7 cores |
| Low over the village street | 60 fps | ~2.6 cores |

The world went from ~27,000 to ~57,000 triangles; Gazebo costs about half a core more on CPU, and
the camera keeps 60 fps.

Not re-run: `tools/track_eval.py`. Its scenarios still work (the figure-eight field and the road
are unchanged), but the backgrounds now contain the new objects, so its numbers may move a little.

### Notes for the article

- The new `docs/img/world_map.png`, and `docs/img/world_views.jpg` (the twelve views above).
- Flying through the bando and the hangar is the obvious video clip for this part.

### Roads flickering on the GPU (2026-12-29)

The user saw the roads and asphalt flicker with `--gpu`, as if the grass wanted to show through.
The cover lies flat 3-9 cm above the grass (roads 8 cm), and the grass was **one 4 km quad of
two triangles**; the main road one 840 m quad.

Trying to reproduce it (with the user's go-ahead for headless GPU runs): fixed cameras over roads,
parking, tracks and the plaza from 2 m to 150 m, and a camera flying along the road at 10 m and
15 m/s, on CPU (ogre2) and on the GPU (Ogre 1.x). No grass came through in any frame. On paper the
depth buffer is not the problem either: with a 24-bit buffer and the near plane at 0.05 m, 8 cm
of separation holds for tens of kilometres at grazing angles.

What the scene did have is the textbook GPU trigger: huge triangles lying on the ground. When the
camera is low, their vertices are kilometres outside the view, and real GPUs interpolate depth
over such triangles with much less care than llvmpipe does. So, without a reproduction:

- the ground is now a grid of 50 m cells (12,800 triangles, generated by `make_world.py`);
- roads, the driveway, fields, the farmyard and the industrial apron are cut into ~20 m pieces
  (`strip()`, `flat()`), with continuous texture coordinates, so they look the same;
- the FPV camera's near plane went from 0.05 m to 0.1 m, which doubles depth precision. On the
  ground the nearest grass in view is ~0.17 m away, so nothing visible is clipped.

(This was also the first report from real flights with `--gpu`: SITL, the FPV window and the
transmitter work in that mode.) Frames on CPU and GPU after the change look like before. Whether the flicker is gone is for the
next flight to show; if not, a screenshot (`s` in the FPV window) of the moment will say more.

The next flight confirmed it: the flicker is gone.

## A ring for autonomous flights (2026-12-29)

The next story is autonomous flight to an object selected on the OSD, and the user asked for a
huge ring to fly through as a test target. `gen_ring()` in `make_world.py`:

- a torus with a 20 m inner diameter and a 1.6 m thick tube, centre 14 m up, 60 m east of the pad,
  axis along x (fly through heading east or west); eight orange and white stripes, so it is easy
  to pick out for CV; two steel legs on concrete footings;
- collisions: 24 cylinders along the tube, plus the legs;
- placement: open grass with a straight approach from the start, 12+ m from the power line, and
  out of view of the `track_eval.py` cameras (figure-eight and road scenarios);
- geometry in one constant, `RING` (centre, inner radius, tube radius, axis yaw), also written into
  the model's description. In ArduPilot's NED frame with home at the pad: N 0, E 60, D -14.

Checked: SDF valid, rendered on CPU from the start, from the side and along its axis (open all
the way through).

Then the user asked for it three times smaller: `RING` is now centre 4.7 m up, inner radius 3.35 m
(6.7 m across), tube radius 0.27 m; the legs and footings scale with the tube. In NED: N 0, E 60,
D -4.7.

## Stage 7: Autonomous pursuit of the tracked target (2026-12-29)

### Goal

The tracker already says where the target is in the image. Stage 7 makes the quad fly at it: SB in
TRACK engages an autopilot layer that turns the tracker's box into attitude commands for
ArduPilot. The user's plan: compute the flight vector, compare it with the target's centroid
(taking the camera's tilt into account), derive pitch / roll / yaw / thrust errors, and send them
to `GUIDED_NOGPS` as `SET_ATTITUDE_TARGET`, again on every new frame. The test target is the
fly-through ring (6.7 m hole, 60 m east of the pad); after this come several rings in a row, then a
generated track.

Decisions the user took after my first reply: SB TRACK engages (no extra switch), a first version
that flies at a static ring with the range from the box size, 8 m/s top speed, `GUID_TIMEOUT` 0.5 s.

### What the ArduPilot source says (read before writing anything)

| Fact (Copter 4.7.3) | What it changed |
|---|---|
| In `SET_ATTITUDE_TARGET` the `thrust` field is, by default, a **climb rate**: 0.5 holds altitude, up to `WP_SPD_UP` above and `WP_SPD_DN` below; real thrust needs `GUID_OPTIONS` bit 3 | No thrust controller to write: vertical = "go up/down", ArduPilot keeps its altitude loop. `WP_SPD_UP/DN` (2.5 / 1.5 m/s by default) went to 5 / 3 |
| `GUID_TIMEOUT` defaults to 3 s: afterwards the attitude is levelled and the climb rate zeroed | 0.5 s: if the sender dies, the quad levels out quickly instead of keeping an old command for 3 s (24 m at 8 m/s) |
| Only guided modes accept the message; the quaternion must be unit length; thrust must not be ignored (else `hold_position`) | type mask `0b00000111` (rates ignored), checked unit tests on the quaternion |
| There is an aux switch function `GUIDED` (55) but none for `GUIDED_NOGPS` | The mode is set over MAVLink (`DO_SET_MODE`), and handed back the same way |

### Design, and where it differs from the first idea

1. **The error is an angle in the world, not a pixel offset.** Pixel -> ray in the camera frame ->
   body (30 deg uptilt) -> NED with the quad's attitude **at the time the frame was taken**
   (`Telemetry.att_at()` interpolates a history of ATTITUDE samples; `TargetTracker` now reports
   when its frame arrived). A pixel stays the same direction in the sky whatever roll, pitch and yaw
   the quad had. The unit test for that: a fixed point in the sky seen from 500 random attitudes
   gives the same azimuth and elevation to 1e-6.
2. **One camera gives a direction, not a distance.** So "fly to the point" became pure pursuit:
   yaw to the azimuth, climb `v * tan(elevation)`, and a speed *policy* in place of a "thrust
   error". For the ring the range comes from the box width and the known size
   (`d = f * W / w`, f = 224 px at 640 px, 110 deg): the approach slows to 4 m/s and, inside 6 m, the
   autopilot **commits**: the ring no longer fits the frame, so the last 2 s are flown on the last
   heading.
3. **Roll stays zero.** A quad flown FPV-style steers with yaw and pitch; roll would only fight
   sideways drift, and that needs a velocity the "no GPS" mode does not have. Not needed in the
   tests (no wind).
4. **Fixed 50 Hz command stream** instead of one command per frame: the tracker runs at 30 Hz and
   sometimes late; an alpha-beta filter on azimuth and elevation covers the gaps. (The telemetry
   thread owns the MAVLink link and sends the newest command, so two threads never share it.)
5. **Hand-over is the safety case.** SB out of TRACK, a stick moved (150 us from where it was at
   engagement), the target lost for 0.5 s, or the fly-through done: the vehicle is put in the mode
   the mode switch (SC) selects *now*. If ArduPilot leaves `GUIDED_NOGPS` itself (a failsafe, SC
   moved) the layer lets go and never fights it. Refused on the ground, unarmed, with a dead link
   or without a healthy target, with the reason on the OSD.
6. **"Healthy" tracker output** is defined by the autopilot layer, since the tracker never says
   "lost": a degenerate box, a box collapsed into the image edge (what CSRT does when the target
   leaves the view, stage 6), a jump of more than 100 px between frames (unless it persists for 5),
   or CSRT alone for more than 0.5 s.

### Testing without a transmitter

`tools/guide_eval.py` (started by `scripts/guide_eval.sh`, which boots the simulation headless and
cleans up) plays the pilot through MAVLink and RC overrides: take off in GUIDED, go to a start point,
dive at the ring with the nose pitched so the crosshair is on it, flip SB, let go. It scores where
the quad crossed the ring's plane. Two sources: a perfect tracker (the ring's exact projection) to
judge the guidance alone, and the real FPV view in a subprocess (camera, crosshair capture, Vit+CSRT,
everything a user flies with).

| Run | Crossed at (ring centre = 0) | Speed |
|---|---|---|
| perfect tracker, start on the axis, 6 m up | 0.06 m | 5.1 m/s |
| perfect tracker, 12 m north, 12 m up | 0.27 m | 5.2 m/s |
| perfect tracker, 10 m south, 3.5 m up | 0.06 m | 5.1 m/s |
| real tracker, start on the axis | 0.43 m (0.06 m sideways, 0.43 m low) | 5.0 m/s |
| real tracker, 12 m north, 12 m up | 0.68 m (0.68 m high) | 4.7 m/s |
| real tracker, 10 m south, 3.5 m up | 0.84 m (0.81 m low) | 4.7 m/s |

The hole's radius is 3.35 m; with the quad's half width about 3.1 m is usable. The real tracker's
tenth of a metre extra is the *box*, not the guidance: the ring stands on legs, so its box reaches
the ground and the box's centre sits ~0.5 m below the centre of the hole, and above it when seen
from above. (A centroid is not the centre of a hole. Worth a picture in the article.)

Hand-over, five scenarios, all passed: SB leaves TRACK, a stick is moved, the target vanishes, the
mode is changed from outside (the layer must not fight it), and SB to TRACK on the ground (refused,
`AUTO: TOO LOW`, mode untouched). Each ends with the vehicle in `ALT_HOLD`, the mode of the test's
SC position, or untouched where ArduPilot decided.

### Bugs found on the way

- A unit test caught the tracker-health jump rule rejecting a jump for **one** frame instead of five:
  it compared against the previous measurement, which was itself the rejected one, instead of the
  last healthy one.
- The harness could not arm: ArduPilot refuses with `Throttle (RC3) is not neutral` when the
  scripted "transmitter" holds mid throttle before arming. Throttle is overridden only after arming.
- The attitude arrives at 25-30 Hz although 50 Hz is requested with `MAV_CMD_SET_MESSAGE_INTERVAL`
  (and position at 17-19 of 20). Interpolation and the 0.1 s extrapolation in `att_at()` cover it;
  the camera-latency compensation (`cam_latency`, 30 ms) is a guess and was not tuned.

### Not done, and limits of these numbers

- Only a **static** target (the ring) was flown; the car, the SUV and the pedestrian are next.
- Every run starts with a well-aimed dive; a poorly aimed capture (target well off the crosshair)
  and the tracker losing the ring mid-flight are untested beyond the simulated loss above.
- No wind, and ArduPilot flies on the simulator's own state (`AHRS_EKF_TYPE 10`), so the attitude is
  perfect; real attitude noise, and the ground speed the pitch feedback uses (a no-GPS drone would
  not have it), are not exercised.
- Moving the autopilot layer off the viewer's process (so that a stuck window cannot starve it) is
  not done.
- After `AUTO DONE` the tracker keeps tracking until SB leaves TRACK, and its box fills the screen.

### Notes for the article

- `docs/img/autoflight_ring.jpg`: six frames of one run, from the dive to `AUTO DONE`.
- Graph from `~/.fpvsim/guide_eval/*.csv` (az / el / range / commanded speed / box size against
  time): the box grows from 24 to 600 px while the range estimate falls from 78 to 5 m.
- The "thrust is a climb rate" finding and the ring-legs-bias finding are the two nice surprises.

### Follow-up: the quad levelled itself on entry (2026-12-29)

**The report.** Flying fast in ACRO (~60 km/h) with a strong nose-down pitch, the pilot finds an
object, selects it, and SB in TRACK: the quad goes to `GUIDED_NOGPS`, levels itself, the pitch
changes and the object that was in view is gone. Could the quad keep the attitude it had?

**Why my tests missed it.** `guide_eval.py` put the quad in `GUIDED_NOGPS` *itself* before the dive
and kept sending attitude commands, so the autopilot layer never had to take over from a manual
mode. The first real flight did exactly that, and there were two causes:

1. **ArduPilot resets its target on entry.** `ModeGuided::angle_control_start()` sets the attitude
   target to roll 0, pitch 0 (current yaw only), body rates 0 and climb rate 0. With no command the
   quad levels at once.
2. **My code sent nothing until the heartbeat confirmed the new mode**, and the heartbeat comes once
   a second: up to a second of "level, hold altitude" at the start of every engagement (and
   `GUID_TIMEOUT` 0.5 s would have levelled it anyway).

On top of that, the guidance capped the speed at 8 m/s, so a quad entered at 60 km/h was told to
slow down to 29 km/h by pitching up ~20 deg, at once.

**Reproduction first.** `guide_eval.py --entry althold`: the pilot holds the 30 deg dive with the
pitch stick in ALT_HOLD (11 m/s), flips SB. The largest change of pitch from the moment of the
switch: 19.2 deg within 0.5 s (the pitch went from -30 to -10 deg and stayed).

**The fix, four parts.**
1. The first attitude command goes out *together with* the mode change (one flush: mode first, then
   the target), whatever the heartbeat says. The heartbeat only confirms the mode afterwards.
2. **Bumpless start**: `Guidance.reset()` takes the entry roll, pitch and climb rate; the commands
   start at exactly those and the difference to the guidance's own commands decays exponentially
   (`blend_tau`, 1 s). A unit test checks the first command equals the entry attitude and that no
   step above 1.5 deg appears on the way to the guidance's own value.
3. **The entry speed is the cruise speed** (up to 20 m/s) instead of being cut to 8 m/s, and the
   slow-down for a known-size target starts far enough out to brake from it at 3 m/s^2.
4. **The pitch for a speed is now quadratic** (`tan(pitch) = 0.0036 v^2`, fitted to the sim: 19 deg
   at 10 m/s, 14.6 deg at 8.3 m/s). The linear 1.9 deg per m/s of the first version would ask for
   32 deg at 17 m/s where the quad needs about 45.

**One more trap, found while thinking about the flow:** the stick takeover rule compared sticks with
their position at engagement. A pilot who holds the pitch stick, flips SB and then lets go (the
stick springs back 300 us) would have taken the quad back at once. For the first second after
engagement the reference now follows the sticks.

| `--entry althold`, 30 deg dive at 11 m/s | Pitch change within 0.5 s / 1 s / 3 s | Crossed at |
|---|---|---|
| before the fix | 19.2 / 19.7 / 19.7 deg | 0.07 m |
| perfect tracker | 2.0 / 4.3 / 6.4 deg | 0.08 m |
| perfect tracker, stick released 0.3 s after takeover | 2.2 / 4.6 / 6.9 deg | 0.09 m |
| real tracker | 1.7 / 4.0 / 6.4 deg | 0.26 m |

The 4-6 deg that remain after a second are the autopilot braking from 11 to its cruise, smoothly.
Regression: the earlier run and all five hand-over scenarios still pass. In one real-tracker run
from a start 12 m up the crossing was 1.3 m above the centre (it was 0.7 m in the first run of the
same scenario): the tracker varies from run to run, within the 3.1 m usable radius.

**Limits.** The test pilot flies ALT_HOLD, not ACRO (holding a pitch in ACRO means closing a loop on
the sticks; the transition into `GUIDED_NOGPS` is the same from any manual mode). Letting go of a
stick *before* the autopilot takes over would level a self-levelling mode like ALT_HOLD by itself,
nothing the autopilot can do about it; in ACRO a released stick keeps the attitude. And the
autopilot still *changes* the attitude after the first moment, because following the target needs
it; it just does so smoothly now.

**For the article:** an assumption my own test bench hid ("the vehicle is already in the mode"), and
a number that makes the point: 19 deg in half a second versus 2.

### Follow-up: "AUTO: NO TARGET" on a second attempt (2026-12-29)

The user saw `AUTO: NO TARGET` with SB in TRACK. Reading the code: `NO TARGET` means no healthy box
within 2 s of SB entering TRACK, and there was a real defect behind it. The tracker-health check
rejects a box that jumps more than 100 px from the **last healthy box**, and that reference was only
cleared when something polled an inactive tracker, which nothing does while SB is out of TRACK. So
after one engagement (say the ring's box filling the frame, centre ~100 px from the crosshair), SB out
of TRACK and back captured a new target at the crosshair, the check called it a jump, the box was
"unhealthy" for the next frames, and the autopilot layer refused at once.

Fixed: the tracker counts captures (`session`) and the health check forgets everything on a new one;
and an unhealthy first result now gets the same 2 s to settle as a missing one (`WAIT`), instead of an
instant refusal. Two unit tests failed before the fix and pass now (43 tests in all). The tracker
itself loads in 0.03 s and captures in 0.01 s, so a slow start was not the cause.

`guide_eval.py --repeat` (SB out of TRACK and back after the pass, in the same viewer session) was
added to check this end to end; it has not been run yet (the user's simulation was running).

### Follow-up: the autopilot follows the box, always (2026-12-29)

**The report.** Every `AUTO: NO TARGET` came with the tracker's box sitting on the object the pilot
wanted. So the tracker was fine and the *autopilot layer's own verdict* was wrong. My first
explanation (a stale "last healthy box" making the first box of a second capture look like a jump)
was one real way to get there, but the principle was the problem: a second opinion on the tracker's
confidence, written by me, that the pilot cannot see or argue with. The recorded tracker runs also
showed `csrt-hold` (the hybrid's "Vit not confident" state) for 39-68 % of the frames in two of the
scenarios, so rules built on it were going to misfire on small, low-contrast targets.

**The new principle: the autopilot follows the box the pilot sees.**
- `TrackerSource` no longer judges confidence: no `csrt-hold` grace, no jump rule. A box is dropped
  only when it is geometrically meaningless (degenerate, centre outside the frame, collapsed into the
  frame's corner).
- Jumps are bounded in the guidance instead (`innovation_max`, 25 deg per box on the line of sight):
  a tracker that re-initialises or picks another object is followed at a limited rate, not with a
  whip of the quad.
- No `NO TARGET` any more: after SB enters TRACK the layer waits for the capture, however long, and
  engages on any valid box.
- **No box** (target left the view, tracker stalled): the quad **flies straight on** (last heading,
  the speed and pitch of the last pursuit, altitude held) instead of levelling out and instead of
  handing control back after 0.5 s; pursuit resumes by itself when a box is back. Control goes back
  to the pilot after 5 s without one (`--auto-lost-timeout`, 0 = never). The OSD says
  `AUTO NO BOX - STRAIGHT ON` in a warning colour, not an error.
- `TOO LOW` (below 2 m) became `ON GROUND` (below 0.5 m and slower than 2 m/s): low flying over a
  field is normal FPV. The guidance still never descends below 1 m on its own.
- What remains refused is what cannot be flown at all: not armed, on the ground (ArduPilot reads a
  positive climb command on a landed quad as a take-off), no telemetry, ArduPilot's RC failsafe.
  The pilot's own overrides (SB out of TRACK, a moved stick, SC changing the mode) are not errors and
  stay.

**Checked in the simulator.**

| Scenario | Result |
|---|---|
| the box vanishes for 1.5 s, 56 m from the ring | state `lost`, flies straight on; box back: `pursuit` again by itself; through the ring, 0.12 m from the centre |
| the box vanishes for good | after 3 s still in `GUIDED_NOGPS`, flying straight at 11.9 m/s, pitch -23 deg; handed back to `ALT_HOLD` at 5 s |
| real tracker, manual entry, then SB out and in again in the same session | passes the ring (0.37 m), the second capture engages (`AUTO ENGAGED`) |
| manual entry (ALT_HOLD, 11 m/s), perfect tracker | pitch change 2.2 deg in 0.5 s, through the ring (0.08 m) |
| SB off / stick moved / mode changed from outside / SB on the ground | hand-over to `ALT_HOLD` / hand-over / lets go without fighting / refused `ON GROUND`, mode untouched |

46 unit tests (the old rule tests were rewritten to the new principle: a `csrt-hold` box is trusted
for five seconds, a jumping box is healthy, `WAIT` is the only answer while there is no capture).

**What this does not cover.** A tracker that follows the *wrong* object with a confident box is
followed too: the pilot sees the box and takes over with a stick or SB. And flying straight on for
five seconds with no box is a choice; `--auto-lost-timeout 0` removes the time limit, a smaller
value shortens it.

## Steering the velocity vector with real thrust (2026-12-29)

### The complaint

Testing the capture on the hangar, the user noticed that the quad almost never brings its velocity
vector onto the target's centroid, most visibly when flying well above it: it would not descend.

### Diagnosis, with numbers

The first version steered the horizontal speed with the pitch and the vertical speed through
ArduPilot's climb-rate loop (the thrust field read as a climb rate), capped three times over: the
guidance at -2 m/s, `WP_SPD_DN` 3 m/s, and `WP_ACC_Z` 1 m/s^2 (default). At 18 m/s that allows a
flight path angle of 6 deg; a target 30 deg below needs 10 m/s down.

- In the user's own log (flights up to 31 m/s) with the target more than 8 deg below the line of
  sight, the wanted vertical speed `v * tan(el)` had a median of -6.3 m/s (worst -36 m/s) and the
  command -1.9 m/s; a third of the commands sat on the -2.0 limit.
- Simulator, start 40 m above the ring, perfect tracker: 29.6 m too high at the ring. Lifting only the
  guidance's limit: 27.2 m. Lifting the vehicle's limits too: 3.2 m. So all three bind.

### The change: option 2, the proper one

`tools/guidance.py` now steers the *velocity vector* and the vehicle gets real thrust
(`GUID_OPTIONS` bit 3):

- desired velocity: horizontal `v cos(el)` along the azimuth, vertical `horizontal speed * tan(el)`
  (the path angle follows the line-of-sight angle whatever the speed);
- a velocity controller (P + I + drag feed-forward; the vertical axis answers thrust at once and has
  its own gains) -> desired acceleration -> thrust vector `T = a - g + drag` -> roll, pitch (from its
  direction, in the yaw frame) and thrust (its vertical component, normalised to `MOT_THST_HOVER`:
  ArduCopter multiplies the throttle by 1 / cos(tilt) itself, I read `get_throttle_boosted`);
- lateral drift is now a real channel: roll cancels it (the old law had roll 0 and no velocity
  feedback sideways);
- `Telemetry` reads the velocity (GLOBAL_POSITION_INT), `MOT_THST_HOVER` and `GUID_OPTIONS`; the
  autopilot layer sets `GUID_OPTIONS` itself when bit 3 is missing (without it a hover thrust of 0.125
  would be read as a climb rate: descend). `config/fpv_quad.parm`: `GUID_OPTIONS 8`,
  `MOT_HOVER_LEARN 0` (a learned hover would drift the thrust the autopilot asks for); `WP_SPD_UP/DN`
  dropped.

### Tuning offline first

A point-mass quad (gravity, quadratic drag, lags in attitude and thrust, the angle boost, a velocity
measurement 0.1-0.25 s late, a 30 Hz tracker through the real camera geometry) took the law from
"works in a sketch" to nine scenarios inside 0.7 m before the simulator was touched, and now lives
in `tools/test_guidance.py` as closed-loop tests, including a model that is wrong (hover thrust
12 % off, drag 30 % off, delay 0.25 s). The real quad then showed what the model lacked; each of
these was found in the simulator and fixed:

1. **A visibility window.** The camera looks 30 deg above the nose, so a target below the horizon
   is in the frame only while the nose is down. Braking for the ring tilted the nose up, the ring
   dropped out of the bottom of the frame, the quad flew on level (4.6 m high in the model).
2. **...but a window that blocks braking** left the horizontal speed too high, the path shallower
   than the line of sight, and the quad arrived 5 m high. Slowing the *3D* speed along the line of
   sight also slowed the descent. Fix: the vertical speed follows the horizontal one along the
   line-of-sight slope (the larger of wanted and actual), so the path angle is right whatever the
   speed; and the range-based slowing down fades out for a target below the horizon.
3. **A bigger margin, and the box itself inside it** (22 deg plus the box's half height): the
   real tracker's box *inflates* near the frame's bottom edge (twice its size within a third of a
   second, the elevation 10-50 deg off) and a stale line of sight is worse than none.
4. **Hover thrust in forward flight.** The quad needs ~20 % less than the hover thrust to hold
   altitude at 11 m/s (body lift), and an integrator at 0.5 took 9 s to learn that: a steady
   0.4 m/s vertical error, 1.5 m high at the ring. The vertical axis got its own gains
   (kv 3.5, ki 2.0).
5. **Commit for the real tracker.** Measured against the true geometry, the azimuth is good to
   0.1-0.4 deg until ~12 m from the ring, then the box inflates and drifts (2, 3, 8, 15 deg off
   inside the last 10 m). The commit used to start at 6 m / half the frame and froze one of those
   readings: 2 m wide of the ring. It now starts when the box fills a fifth of the frame (about 12 m)
   and lasts as long as the range there was needs. An innovation gate (6 deg plus 60 deg/s, 10
   frames to believe a box that stays elsewhere) leaves out single glitch boxes. A target that
   reaches the frame's edge close by, or vanishes close by, now commits instead of being "lost".

### Results (Gazebo, final version)

| | Perfect tracker | Real tracker (Vit+CSRT) |
|---|---|---|
| level with the ring | 0.08 m | 0.54 m |
| 12 m off the axis, 12 m up | - | 0.38 m |
| 10 m off, 3.5 m low | - | 0.74 m |
| 25 m up | 0.01 m (9 m/s) | **5.3 m high, not through** (an earlier run of the same: 1.1 m) |
| 40 m up | **0.04 m (17 m/s)**; the first version: 29.6 m | **2.6 m high** (through by 0.5 m) |
| sliding sideways at 2.3 m/s at entry | 0.05 m | - |
| manual-mode entry, pitch change within 0.5 s | 2.9 deg | 2.6 deg (before the previous fix: 19 deg) |
| SB out and back in, same session | - | 0.26 m, second capture engages |

The five hand-over scenarios (SB off, stick, target lost for good, mode changed from outside, SB on
the ground) and the 1.5 s blind interval (lost, then pursuit resumes by itself, 0.02 m) pass on the
new controller (run before the last two commit changes; the commit changes affect only `commit`
and the glitch gate, and were not re-run for these).

### What is still wrong

- **The real tracker from a steep, high approach.** Two of three runs from 25-40 m up miss or only
  just get through. The last trace (25 m, 5.3 m high): the box was 1.8x too big from 26 m out, so
  the elevation was read 8 deg too shallow (-8.6 deg against -17.6 true), the commit at "a fifth of
  the frame" froze that line, and the quad, braking in the commit, stalled 5 m above the ring
  (0.14 m/s at the plane). With a perfect tracker none of it happens, which is the evidence it is
  the tracker's box, not the control. Ideas, not done: do not brake in a commit of a steep target,
  use the target's size (known for the ring) to correct the elevation, commit later from above
  than from the side, or give the CV side a tighter box for such targets.
- Only a static target was flown (the ring); the hangar the user tried was not flown in the
  simulator. The user's own flight with the hangar is what started this.
- ArduPilot still flies on the simulator's truth (`AHRS_EKF_TYPE 10`); the velocity the controller
  uses would come from a GPS or an EKF on a real quad, with its own noise and delay.
- The commit changes (earlier commit, innovation gate) were last verified with the real tracker on
  three starts and with the perfect tracker on three; the event tests were not repeated after them.
- 63 unit tests (10 closed-loop on the point-mass model) pass.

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

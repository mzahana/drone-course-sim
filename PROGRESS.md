# Progress & session handoff

**Read this first.** It is written so a new session with no prior context can pick the work up
without re-deriving anything. Newest work at the top of "Done". Every gotcha and its cost is in
[`docs/spike-notes.md`](docs/spike-notes.md) — read that before debugging anything that smells
environmental.

---

## 1. What this project is

A practical drone course for a fellowship cohort of selected senior undergraduates:
**2 days/week for 2 weeks, 3 hours per day — 12 contact hours total.**

The course is taught as three layers: hardware assembly, the PX4 autopilot, and the application
layer on an onboard computer. Heavy on simulation and live coding, with a hardware session on a
real X500 V2 + SIYI A8 mini + Raspberry Pi 5 / Jetson Orin Nano.

**Capstone:** the drone follows a moving *ground* target — detect it with YOLO11n, locate it on
the ground plane, estimate where it is going, and fly a standoff above and behind it. The same
code runs in SITL and on the real aircraft. (An earlier air-to-air leader-follower version was
deliberately dropped: two aircraft under student code is not a risk worth taking, and the
architecture is identical anyway.)

## 2. Where everything lives

| What | Where |
|---|---|
| **Simulation environment (this repo)** | `~/src/drone-course-sim` → `git@github.com:mzahana/drone-course-sim.git` |
| **Course design document** | `~/src/courses/robotics/autonomous-aerial-systems/COURSE_PROPOSAL.md` (in the `courses` repo) |
| Source material (past courses) | `~/src/drone_courses/*.pptx`, `*.docx`, `codes-*.zip` |
| Throwaway PX4 clone used for inspecting airframes/models | `~/src/drone_courses/spike/PX4-Autopilot` (1.8 GB, deletable) |

The course design document holds the session plan, the theory broken into six teachable steps,
the given-vs-written split, the scoring rubric, and the mini-project catalogue. The **slides**
live at `~/src/courses/robotics/autonomous-aerial-systems` — a Beamer theme, a shared TikZ figure library and one deck
per day; `make` builds all four. Read `slides/STYLE.md` before editing any of them.

Reusable packages that exist elsewhere on this machine and are meant to be pulled in later:
`mav_navigator_ros` (flight state machine + trajectory planner), `mav_controllers_ros`
(geometric controller), `multi_target_kf`, `geo_tuner`, `yolov8_ros`, `siyi_ros2` + `siyi_msgs`.
Most are ROS 2 Humble and need a Jazzy port. They live under
`~/d2dtracker_cuda_shared_volume/ros2_ws/src` and `~/ros2_ws/src`.

## 3. Environment facts worth knowing before you start

- The host is Ubuntu 24.04 with **ROS 2 Jazzy and Gazebo Harmonic 8.11 already installed**, and
  an RTX 5090.
- **There is no passwordless sudo.** You cannot `apt install` on the host. Docker works without
  sudo, so all work happens in the image.
- The host runs other simulations (a `d2dtracker_cuda` container with its own Gazebo).
  **Never run the course container with `--network host`** — see the isolation note below.

## 4. How to run it

```bash
cd ~/src/drone-course-sim
./build.sh          # GPU image (:jazzy-gpu) if Docker can use an NVIDIA GPU, else :jazzy
./run.sh --fresh    # new container from the newest image; plain ./run.sh re-enters
```

`build.sh --cpu` / `--gpu` force a variant; the raw command is
`docker build --build-arg TORCH_VARIANT=cpu|cu128 -t ... -f docker/Dockerfile .` (context is the
REPO ROOT). GPU detection for all three scripts is `docker/gpu.sh`. This host has an RTX 5090,
so it gets the GPU image; test the CPU path with `./build.sh --cpu` and `./run.sh --cpu`.

Inside the container:

```bash
course doctor        # verifies everything; start here if anything looks wrong
course sim           # PX4 SITL + Gazebo with the course aircraft
course bringup       # MAVROS + gz bridges + TF tree   (second terminal)
course verify        # asserts the camera optical frame is correct
course test          # end-to-end scenario check
course new lab4      # scaffold a lab skeleton into the shared volume
course solution 4    # reveal the reference solution
course score         # grade a running mission against ground truth
course qgc           # QGroundControl
course desktop       # browser desktop, for machines with no working X11
course rviz          # RViz with the course layout
course log           # copy the newest PX4 log into the shared volume
```

Test recipe used throughout development (headless, isolated, no GUI needed):

```bash
docker run -d --name dc-test -e GZ_PARTITION=course_test -e ROS_DOMAIN_ID=47 \
    drone-course-sim:jazzy sleep infinity
docker exec -d dc-test bash -c 'HEADLESS=1 course sim > /tmp/sitl.log 2>&1 < /dev/null'
# wait ~60 s
docker exec -d dc-test bash -c 'source /opt/ros/jazzy/setup.bash; \
    source /opt/course_ws/install/setup.bash; \
    ros2 launch drone_course_sim sim_bringup.launch.py > /tmp/bringup.log 2>&1'
# wait ~45 s, then
docker exec dc-test bash -c 'source /opt/ros/jazzy/setup.bash; \
    source /opt/course_ws/install/setup.bash; course verify'
```

**Build takes ~10 min** from cold on the PX4 layers. Image is ~3.7 GB to download, **~14 GB on
disk**. Iterating on anything that touches `models/`, `px4/` or the PX4 clone re-triggers the PX4
build (~5 min); touching only `ros2_ws/` or `docker/scripts/` is seconds.

## 5. Status

| Piece | Status |
|---|---|
| ROS 2 Jazzy + Gazebo Harmonic + PX4 v1.17 + MAVROS in one image | **done**, validated |
| Self-contained sim assets (airframe, gimbal, world) | **done**, asserted at build time |
| Camera into ROS (`/camera/image_raw`, `camera_info`) | **done**, ~25 Hz |
| TF `map -> base_link -> camera_optical_frame` | **done**, full chain asserted by `course verify` |
| Gimbal control from ROS topics | **done** — angle, rate, watchdog |
| Ground truth for scoring | **done** — `/target/ground_truth`, `/drone/ground_truth` |
| YOLO11n detector on the camera stream | **done**, 42 ms/frame on CPU at 960 px |
| Moving ground target + scenario tiers | **done**, 8/8 end-to-end checks pass |
| Detector blackout injector | **done** |
| Reference solutions for every lab and the capstone | **done**, flown and scored |
| Scoring script | **done**, `course score`, validated at tiers 0-3 |
| Lab skeletons and solutions | **done**, generated from the solutions |
| QGroundControl in the image | **done**, v4.4.4, extracted not run |
| Browser desktop fallback (noVNC) | **done**, `course desktop` |
| Beamer slides | **done**, 4 decks, 279 slides |

## 6. Done, with the reasoning that is expensive to re-derive

### The aircraft in RViz, and the gimbal frames moved to where the gimbal really pivots

**Gimbal joints now pivot where Gazebo pivots them.** The URDF had all three revolute joints at
zero translation, i.e. pivoting at the mount, 0.02 m above `base_link`. The SDF's joints pivot
about their own `<pose>` points, and the pitch pivot is 0.16 m lower, at the camera. Rotations
were right and positions were not: `camera_optical_frame` sat **16 cm above the lens**, and at
35° pitch Gazebo's `camera_link` was 0.10 m from where TF put it. `course verify` could not see
it, because it only checks at zero joint angles, where the link origins do coincide. That is
also where Step 3 of the spike notes went wrong: the links coincide at the gimbal *model origin*,
not at the rotation centre.

Each link frame now sits at its joint's pivot, and the optical frame at the camera sensor. Joint
names, axes, limits, rotations and the mount offset are unchanged, so the build-time mount check
and every sign convention stand. At zero angles:

| frame | before | now |
|---|---|---|
| `cgo3_vertical_arm_link` | (0, 0, 0.02) | (0.026, 0, 0.02), the yaw pivot |
| `cgo3_horizontal_arm_link` | (0, 0, 0.02) | (0, 0, −0.142), the roll pivot |
| `camera_link` | (0, 0, 0.02) | (0.041, 0, −0.142), the pitch pivot |
| `camera_optical_frame` | (0, 0, 0.02) | (0.074, 0, −0.142), the sensor |

Checked against Gazebo link poses at four gimbal poses (level; pitch −35°; pitch −35° with
yaw +30°; pitch −69° with yaw −46°): worst difference **1.4 mm and 0.5°**, which is sampling
skew while the gimbal settles, against 99 mm before. `course verify` passes, and `view_frames`
gives the same frames and parent/child links as before.

Effect on the capstone: none measurable. Six tier-0 runs of the reference solution, same image,
only the URDF swapped, RTF 1.00: new 40.0 / 81.2 / 76.4, old 81.8 / 32.2 / 84.2. Each URDF
collapses once in three (see the open issue on early FOLLOW losses), and the rest overlap.

**Visuals.** The URDF now draws the Gazebo meshes, and the lab layout `course.rviz` has a
RobotModel display. The meshes are installed into the package share by `CMakeLists.txt` straight
from `models/`, so git holds one copy. The image copies only the package into its workspace, so
the Dockerfile passes `-DCOURSE_MODELS_DIR` pointing at the PX4 tree, and the build fails if the
meshes are missing.

**The Day 3 slide image** `day3-frames-on-aircraft.png` is now an RViz screenshot:
`make_media.sh frames` (RViz config `frames_on_aircraft.rviz`, gimbal at the capstone's 35°).
The axes come from `tools/media/frame_axes.py`, not the TF display. The TF display draws names
in white (invisible on the slide's background) and ignored a per-frame filter from the config.
Its replacement draws frame-locked markers, so every arrow is still placed by the live `/tf`.

### Gimbal ROS command interface

| Topic | Type | Use |
|---|---|---|
| `/gimbal/cmd/angle` | `Vector3Stamped` (rad) | absolute — "look there" |
| `/gimbal/cmd/rate` | `Vector3Stamped` (rad/s) | closed-loop tracking |
| `/gimbal/attitude` | `Vector3Stamped` (rad) | measured, from the joints |
| `/gimbal/saturated` | `Vector3Stamped` | per-axis limit flag |

`Vector3` is always `x=roll, y=pitch, z=yaw`. Roll is not commandable, matching the A8 mini.

**Why not MAVROS, and do not "fix" this later.** On the real aircraft the A8 mini hangs off the
*onboard computer* over Ethernet — PX4 never sees the commands — so driving it from ROS is the
faithful arrangement, not a shortcut. Separately, MAVROS exposes gimbal control as *services*,
which block the executor and are unusable in a 30 Hz pixel-error loop.

PX4 does not fight this: `GZGimbal::Run()` publishes joint commands only inside
`if (pollSetpoint())`, i.e. only when a new setpoint arrives. It does **not** stream.

### Gimbal on the real aircraft: `hardware/gimbal_adapters/siyi_gimbal_adapter`

The student code only knows `/gimbal/...` (radians). On the aircraft, `siyi_gimbal_adapter`
maps those onto the `siyi_ros2` driver (`/siyi/...`, degrees), turns `/siyi/attitude` into
`/gimbal/attitude`, `/gimbal/saturated` and `/joint_states` (same joint names as the sim, so the
same TF tree). Chosen over rewriting the course interface to SIYI's, so the gimbal can be
swapped by writing one new adapter. Not in the sim image (it needs `siyi_msgs`); built on the
onboard computer next to the driver. Tested against fake driver traffic with the real
`siyi_msgs`; **not yet run on the real A8 mini**. The signs default to +1 (both sides use pitch
negative = down, yaw positive = right) and must be confirmed with the bench check in its README.

### Self-contained simulation assets

`models/` holds `course_x500_base`, `course_x500`, `course_gimbal`, `x500_course_gimbal`;
`worlds/` holds `course_world.sdf`. Nothing is inherited from whatever PX4 ships. The build
**asserts** it — any `model://` reference that is not a `course_*` asset fails the build.

PX4 spawns models from `PX4_GZ_MODELS` and globs `PX4_GZ_WORLDS` to generate make targets, and
`gz_env.sh` overwrites both at run time — which is why the assets are installed *into* the PX4
tree at image build rather than pointed at from outside. Airframe `4090_gz_x500_course_gimbal`
gives the make target `gz_x500_course_gimbal_course_world`. No PX4 source changes are needed.

### Model fixes (see `models/README.md` for the full rationale)

- FOV 2.0 → 1.414 rad. The stock lens is a 114.6° fisheye; the A8 mini is ~81°.
- Joint controllers can now integrate: `i_max`/`i_min` were pinned to `0`, making `i_gain` dead
  code and leaving a 2.4° standing pointing error — 1.2 m on the ground at 28 m slant range.
- Literal `3.14` replaced with pi (a built-in 0.09° error).
- **Kinematic conventions deliberately unchanged**: PX4's gimbal control depends on the joint
  signs, so flipping the mount silently inverts commanded yaw and roll. Frames are handled
  explicitly in the URDF instead.

### Ground target and scenario tiers

`course_target_vehicle` drives a route set by `target_route_node`'s `tier` parameter:

| Tier | Route | What it tests |
|---|---|---|
| -1 | idle, publishes nothing | lets a test or a person own `/target/cmd_vel` |
| 0 | stationary | does the loop close at all |
| 1 | laps of the road circuit | steady-state lag -- the feedforward lesson -- and four corners a lap |
| 2 | tier 1 plus two stop lines a lap | the degeneracy when a stopped target has no heading |
| 3 | tier 2 plus scheduled blackouts | prediction and graceful degradation |

**Every route is bounded.** The first version of tier 1 drove in a straight line forever: within
seconds the target was hundreds of metres away, far out of detection range, and the scenario was
neither testable nor teachable. Since 2026-12-08 the car drives a road: the circuit in the desert
world, 50 by 110 m, within 80 m of the pad (spike note 65). It follows its lane by pure pursuit
on its own pose, so it stays on the road through every speed change.

`/target/ground_truth` (`nav_msgs/Odometry`) is the scoring signal. Never for flight.

### `course test` -- the end-to-end check

`course test` asserts, against a live sim, the things a lab actually depends on:

```
  ok   map -> camera_optical_frame resolves
  ok   camera publishing                    [268 frames]
  ok   detector publishing                  [118 messages]
  ok   detector FINDS the target vehicle    [118 hits, best conf 0.81]
  ok   ground truth odometry available
  ok   target responds to cmd_vel           [moved 17.1 m in 6 s at 3 m/s]
  ok   blackout silences detection          [0 hits during blackout]
  ok   detection recovers after blackout    [13 hits after]
```

It has since earned its keep twice over. It caught the target-facing change that made the
detector blind from the ground, and it caught its own bug: driving the target for six seconds to
prove `cmd_vel` works moves it 17 m, out of frame, so the blackout-recovery check that followed
failed for reasons that had nothing to do with blackouts. It now puts the target back first.

Run it with `tier:=-1` so the test owns `/target/cmd_vel`. The detection check is the one that
matters: every other check can pass while the detector quietly sees nothing, and the first person
to notice would be a student in the middle of Lab 4.

### YOLO11n detector

Course-provided infrastructure — students consume `/detections`, they do not write the detector.

| Topic | Type | Direction |
|---|---|---|
| `/camera/image_raw` | `sensor_msgs/Image` | in |
| `/detections` | `vision_msgs/Detection2DArray` | out |
| `/detector/image_annotated` | `sensor_msgs/Image` | out, optional |
| `/detector/blackout` | `std_msgs/Float64` | in — seconds to go blind |

**42 ms per frame at `imgsz=960`, conf 0.20**, throttled to 10 Hz. Not 640: at 640 a target
64 px tall in a 1280-wide frame letterboxes down to ~32 px, YOLO finds no vehicle at all, and
reports an *aeroplane* at 0.73 instead. 640 costs 25 ms and is worthless from the air. It **drops** frames rather
than queueing them: a backlog produces detections describing where the target used to be.
Detections carry the image's stamp and frame, never the clock's.

`/detector/blackout` is the robustness-lab tool — publish a duration and the detector silently
stops reporting (still publishing empty messages) so students can watch their tracker coast on
prediction, or fail to.

The image, `camera_info` and detections all carry **`camera_optical_frame`**. This was wrong at
first: Gazebo stamped them `camera_link`, whose +x points *backwards* on this gimbal, and student
projection code reads `header.frame_id` directly — every geolocation would have been quietly
rotated. Fixed in the model's `gz_frame_id`.

The build runs a **detector self-test** against a baked sample image and fails if the model finds
fewer than 3 objects. A weights file that loads but returns nothing is otherwise a silent failure
that surfaces mid-lab.

### The capstone actually flies: what it took, and why each thing mattered

The reference solution was written, run against ground truth, and scored. The first honest
score was **13.3 / 85**. Getting to **67.6 / 85** took six separate defects, every one of which
was invisible from reading the code and obvious from one measurement. They are listed because
each is also a lesson the course now teaches.

| What was wrong | How it showed up | Fix |
|---|---|---|
| Detector ran at `imgsz=640` | A target 64 px tall in a 1280-wide frame is 32 px after letterboxing, right on YOLO's recall cliff. It reported an **aeroplane** at 0.73 and no vehicle at all | `imgsz=960`: truck at 0.58 for 42 ms |
| Gimbal `yaw_sign` was a guess, and wrong | The pointer drove the target *out* of frame; FOLLOW lasted 9 s | Measured: +23.5° of yaw moves the image content 353 px left, so the sign is **+1** |
| Pointer only reacted to pixels | One lost frame became a lost target for good, because nothing ever looked back | It now falls back to the filter's prediction, projected into the optical frame, feeding the same PID |
| Guidance sent `Kp·e` as the velocity *feedforward* | PX4 adds its own position P term, so the gain was double: the aircraft ran 5 m past a stationary target | The feedforward carries `v_T` only. The proportional term is PX4's `MPC_XY_P` |
| Stationary-target fallback sat directly overhead | Nadir view; detections went to zero while hovering over a truck in plain sight | Hold the current bearing at the standoff distance, as the course document always said |
| Look angle was 45° and drifting steeper | See the table below | 12 m up, 18 m back: a 34° look-down |

**Detection confidence against look-down angle**, measured on this target at 960 px:

| look-down | 30° | 40° | 45° | 50° | 55° | 60° | 70° |
|---|---|---|---|---|---|---|---|
| truck confidence | 0.49 | 0.51 | 0.40 | 0.27 | 0.13 | none | none |

COCO contains almost no pictures of vehicles taken from above, so a near-nadir pickup is not
something YOLO was ever taught to recognise — past 60° it reports an aeroplane instead. **The
detector, not the geometry, chooses the look angle.** That is the course's "how well you see
determines how you are allowed to fly" lesson, with numbers, and it is why the standoff is 18 m
behind rather than 12.

Scores at the end, 180-second runs, reference solution:

| tier | on station | estimate RMS | kept in frame | automated total |
|---|---|---|---|---|
| 0 stationary | 100% | 1.8 m | 99% | 84.8 / 85 |
| 1 out and back | 45% | 1.9 m | 96% | 67.6 / 85 |
| 2 corners and stops | 71% | 1.5 m | 97% | 75.9 / 85 |
| 3 plus blackouts | 51% | 4.3 m | 85% | 55.7 / 85 |

Re-measured 2026-12-07 on the `:jazzy-gpu` image, after the fixes in spike notes 48-57 and the
simplification of note 58 (one tracker restart rule, LOST = hold, sweep, RTL, no yaw-limit
handover). Headless, real-time factor 0.98-1.00; mean of 2 runs at tiers 0-1, 5 at tiers 2-3.
These were the quoted numbers until the 2026-12-08 re-validation below:

| tier | on station | estimate RMS | kept in frame | automated total | runs |
|---|---|---|---|---|---|
| 0 stationary | 100% | 2.5 m | 99% | 82.2 / 85 | 84.9, 79.4 |
| 1 out and back | 47% | 1.5 m | 99% | 68.8 / 85 | 68.5, 69.1 |
| 2 corners and stops | 70% | 2.0 m | 95% | 73.8 / 85 | 69.8, 74.8, 75.6, 73.7, 75.2 |
| 3 plus blackouts | 64% | 2.7 m | 91% | 69.5 / 85 | 68.4, 68.8, 68.4, 69.9, 72.2 |

**Superseded 2026-12-08** by the re-validation after spike notes 60-62 (10 Hz detector,
stabilised gimbal, smoothed guidance); same 14-run protocol, on the old grass field with the
out-and-back and corners routes. These were the quoted numbers until the desert road below:

| tier | on station | estimate RMS | kept in frame | automated total | runs |
|---|---|---|---|---|---|
| 0 stationary | 100% | 1.1 m | 100% | 85.0 / 85 | 85.0, 85.0 |
| 1 out and back | 42% | 1.4 m | 100% | 67.5 / 85 | 67.8, 67.2 |
| 2 corners and stops | 65% | 1.8 m | 98% | 73.0 / 85 | 75.1, 73.8, 70.4, 71.7, 74.1 |
| 3 plus blackouts | 61% | 2.5 m | 95% | 69.5 / 85 | 72.8, 68.1, 68.2, 66.0, 72.3 |

Totals are unchanged within the spread; estimation and framing improved, time on station lost
about 5 points to `smooth_tau` (spike note 63). No RTL in 14 runs; LOST 7 times at tier 2 and
12 at tier 3, all reacquired.

**Superseded 2026-12-08** by the desert world and the road routes (spike note 65): the car
drives the circuit, tier 2 adds two stop lines, and the nodes' `min_confidence` is 0.25. Same
14-run protocol. **These are the quoted numbers:**

| tier | on station | estimate RMS | kept in frame | automated total | runs |
|---|---|---|---|---|---|
| 0 stationary | 100% | 2.2 m | 100% | 84.2 / 85 | 84.1, 84.3 |
| 1 laps of the circuit | 63% | 1.2 m | 100% | 74.0 / 85 | 74.0, 73.9 |
| 2 plus stop lines | 70% | 1.3 m | 100% | 75.8 / 85 | 75.8, 75.9, 75.9, 75.7, 75.9 |
| 3 plus blackouts | 67% | 1.4 m | 100% | 75.0 / 85 | 75.3, 74.6, 74.9, 75.2, 75.1 |

No LOST and no RTL in 14 runs, and the target never left the frame. The spread is a third of
what it was on the field: a car that keeps to a lane and slows for its corners is a steadier
target than one that U-turns.

Notes on the 2026-12-07 runs above: tier 0 run 2 had a steady 3.2 m offset in every fix (no outliers, no restarts). Most likely the
simulator's heading error, which differs between starts, was larger in that run (not checked: the bag has no EKF2 yaw). It is
the whole of the tier-0 drop from 84.9. One run of ten at tiers 2-3 went to RTL (tier 2 run 1:
LOST, reacquired, LOST again 9 s later and the 12 s sweep did not find the car). The simpler
LOST costs that against note 54's version, which had no RTL in ten runs. Tier 3 entered LOST 10
times in 5 runs and reacquired every time. All 14 runs were bagged: no fix of ~12,000 was more
than 6 m from truth, so note 57's bad restart did not recur. What still costs points at tiers
2-3 is the constant-velocity filter overshooting the car when it brakes for its stop (see open issues).

An earlier tier-3 run scored 19.1 because the first blackout began on the tick the target set
off (spike note 51), before that was fixed.

The gradient is the right shape. Tier 0 is nearly full marks, as "does the loop close at all"
should be; its 2.2 m estimate error is the viewpoint (the aircraft settles behind the parked
pickup, and from behind the box centre lands about 2 m off; spike note 65). Tier 2 scores a
little *above* tier 1, which is not a mistake: its car stands at a stop line for 10 s a lap,
and a parked car is easy to stay on. Tier 3 has the worst estimate of the moving tiers, because
a blackout is the one thing a filter cannot see through, only coast through.
Every tier is a pass, none is a walkover, and all four are beatable.

### The desert world, and the road the target drives

Since 2026-12-08 `course_world.sdf` is a desert: sand, dunes, and two roads (`models/course_desert`,
all generated by `make_desert.py`). The scored tiers drive the CIRCUIT, a two-lane road beside
the pad; the HIGHWAY that shares its west side is for demonstrations at road speed
(`target_route_node` with `road:=highway speed:=16.67 max_lat_accel:=2.0`). `make_desert.py`
also writes the lanes the route node follows (`config/road_*.csv`), so the road drawn and the
road driven cannot disagree. The earlier grass field is `worlds/field_world.sdf`, started with
`course sim field`; it is named course_world too, so every topic and node is unchanged. Results
and the 60 km/h runs: spike notes 64-65.

### `map -> base_link`, and why MAVROS does not publish it

`vehicle_tf_node` publishes it from `/mavros/local_position/pose`. MAVROS *can* publish this
itself via `local_position`'s `tf.send`, and that is the obvious thing to reach for — but its
plugins run as **sub-nodes that never receive the parameters file**. `use_sim_time` included.
Confirmed directly: `use_sim_time` reads True on `/mavros` and False on
`/mavros/local_position`, and `tf.send` stays False no matter what the YAML says (it can only
be set at runtime with `ros2 param set`).

So `tf.send` is deliberately left **off** in `config/mavros_px4.yaml`, and the transform is
published by a course node that runs on the same clock as everything else. This is also the
honest arrangement: on the real aircraft this transform is an EKF2 *estimate* arriving over
MAVLink, and `/mavros/local_position/pose` is exactly what a student's node consumes there too.

### Verified camera frame

`course verify` asserts optical z = forward, x = right, y = down. The two original bugs were a
mount offset of 0.26 m that should have been 0.02 m, and a wrong rotation composition. Both were
fixed by **reading link poses out of a running simulation** rather than deriving three chained
180° rotations on paper. Do the same if it ever breaks again.

### Network isolation — do not undo this

gz-transport discovers peers by multicast and is **not** scoped by `ROS_DOMAIN_ID`. With host
networking and no `GZ_PARTITION`, a PX4 instance finds *any* Gazebo on the network and spawns its
model into that world. This actually happened during development: a test container attached to
the host's running `d2dtracker_cuda` simulation. In a classroom it means thirty students sharing
one simulation. `run.sh` therefore uses bridge networking, a per-user `GZ_PARTITION`, a per-user
`ROS_DOMAIN_ID`, and `ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST`.

## 7. Next, in order

Everything on the original list is done. What is left is rehearsal, not construction:

1. **Publish the image to a registry** and set `IMAGE` in `install.sh`. Until then a student
   machine cannot `./install.sh` — it falls back to telling them to build locally, which takes
   half an hour.
2. **Record the demo videos.** Every `\dcvideoplaceholder` in the decks is a recording that has
   not been made. Never run a live demo without a recorded fallback.
3. **Hardware rehearsal** on the real X500 V2 + A8 mini + RPi 5 / Orin, and check the Day 1
   mass and thrust numbers against the actual airframe (see open issues).
4. **Dry run with two test students** on clean laptops, one Linux and one Windows/WSL2.

## 8. Open issues

- **Does `/siyi/attitude` report joint angles or horizon-referenced angles?** The TF tree needs
  joint angles (relative to the airframe). If the A8 mini reports horizon-referenced pitch and
  roll, the aircraft TF is off by the aircraft's tilt. Check and fix are in
  `hardware/gimbal_adapters/siyi_gimbal_adapter/README.md` (the fix is publishing the 0x26
  encoder angles from `siyi_ros2`).
- **EKF2 yaw sits 5-6° off simulator truth.** Not ours: reproduced with stock PX4, the stock
  x500 and the stock world. It is the largest single term in the geolocation error budget
  (a yaw error rotates the bearing ray about the vertical, so ~0.1 × ground range of lateral
  error). The scoring thresholds and the Day 3 error budget are both set with this in mind.
  Full reasoning is in `worlds/course_world.sdf` next to the magnetic field.
- The Day 1 deck's thrust-to-weight worked example lands at **1.79**, below the 2:1 rule the
  same slide teaches, for the X500 V2 with an A8 mini and an Orin. The deck says so plainly
  rather than hiding it, but the mass budget should be checked against the real airframe at the
  hardware rehearsal.
- `/mavros/gimbal_control/manager/pitchyaw` returns DENIED regardless of control acquisition.
  Worked around by not using it; documented in the spike notes, not fixed.
- Gimbal residual pointing error 0.3° single-axis, 1.1–1.4° on a combined move. Acceptable; the
  joint gains are where to look if tracking ever needs tighter pointing.
- The `Pickup` mesh is vendored from Gazebo Fuel (Nate Koenig / Open Robotics). Attribution is
  in `models/README.md`; its licence is not stated in the model metadata.
- **The URDF's gimbal geometry is the simulated CGO3's, not the A8 mini's.** The pivots and the
  lens position were measured in Gazebo. On the aircraft the same URDF puts the optical frame
  wherever the CGO3 would have it. Measure the A8 mini's mount offset, pivot and lens positions
  at the hardware rehearsal. Until then, expect a few centimetres of lever-arm error on the real
  aircraft, which is small next to the EKF2 yaw term.
- ~~Tier 0 is flaky: track dropped about 6 s after FOLLOW~~. Explained and fixed 2026-12-03:
  spike notes 48 (detections dropped while waiting for TF on one thread) and 50 (target
  accelerating at 6 g, gate locking the track out). Four tiers, two runs, no drop after FOLLOW.
- ~~Every tier-3 blackout lands on the target's stop; LOST does not reacquire~~. Fixed
  2026-12-06: blackout period is now 7/6 of the route cycle so blackouts walk around the circuit
  (spike note 53); LOST scans a full period and holds its heading (54); the tracker restarts
  only on two agreeing fixes (55). Simplified 2026-12-07 (note 58): one RTL in ten runs at
  tiers 2-3, accepted as the price of code students can explain.
- **The constant-velocity filter overshoots the car at its stop.** Known limitation, kept on
  purpose: it is the tier 2-3 lesson (a model that cannot brake). When the car stops, the
  track runs on at ~3 m/s, guidance follows it, the look-down steepens past YOLO's range and
  LOST follows; recovery takes 1-8 s. Teams that add a stop model or a velocity decay beat the
  reference here.
- **One unexplained restart, tier 2 run 4 (2026-12-06); not seen since.** All 14 runs of the
  2026-12-07 validation were bagged and no fix was more than 6 m off truth. The track restarted at (-4.3, -0.9)
  between restarts at (14.7, 19.5) and (13.4, 21.9) 3 s apart: it cannot have been the car.
  That run scored 65.0 (worst estimate 33 m); the other 9 runs at tiers 2-3 show nothing
  like it (spike note 57). Tier 2 was not bagged in that iteration, so the source (a false detection twice,
  or something else) is unknown. Next: bag every tier and run `an6.py` until it recurs.

## 9. Conventions

- Course-provided ROS code is pre-built into the image at `/opt/course_ws`. **Student** code goes
  in the shared volume at `~/shared_volume/ros2_ws/src` (host:
  `~/drone_course_shared_volume/ros2_ws/src`).
- Anything that would break a lab is guarded **at image build time**, so it fails the build
  rather than the class. Existing guards: numpy stays 1.x, `cv_bridge` imports, model SDFs are
  valid XML, models are self-contained.
- Every non-obvious decision gets its reasoning written down next to it, because the cost here is
  rediscovery, not typing.

# Drone Course — Simulation Environment

The container students use for the **Autonomous Aerial Systems** course, and the reference
environment the course material is written against.

| Component | Version |
|---|---|
| Ubuntu | 24.04 (noble) |
| ROS 2 | Jazzy, `desktop-full` |
| Gazebo | Harmonic (Sim 8.x) |
| PX4 | v1.17.0 |
| Autopilot bridge | MAVROS 2.14 |
| Perception | Ultralytics YOLO11n (weights baked in) |

The course project is **following a moving ground target from the air**: detect it, work out
where it is on the ground, estimate where it is going, and fly a standoff above and behind it.
The same code runs in simulation and on the real X500 V2 with a SIYI A8 mini.

---

## Quick start (students)

```bash
git clone <this repo> && cd drone-course-sim
./install.sh          # checks Docker and the GPU, pulls the image, creates the shared volume
./run.sh              # drops you into the container
```

With an NVIDIA GPU, optionally build the GPU image and switch to it (details in
[`docs/prework.md`](docs/prework.md) §4):

```bash
./build.sh            # detects the GPU: builds drone-course-sim:jazzy-gpu, or :jazzy without one
./run.sh --fresh      # a new container from the newest image; the shared volume is kept
```

Inside the container:

```bash
course doctor         # verifies PX4, Gazebo, MAVROS, TF and the GPU
course sim            # brings the simulation up
```

Your code lives in `~/shared_volume/ros2_ws/src` **inside** the container, which is
`~/drone_course_shared_volume/ros2_ws/src` **on your own machine**. Edit it with your normal
editor on the host; build and run it inside the container. Nothing you write is lost when the
container is removed.

---

## Design decisions worth knowing

These are the choices that cost time to rediscover, so they are written down rather than
buried in the Dockerfile.

**One Gazebo, not two.** ROS 2 Jazzy's `ros_gz` ships Gazebo Harmonic through the
`gz_*_vendor` packages. Installing Gazebo *again* from the OSRF repository — which is what
PX4's own setup script does — leaves two installations in the image and a bridge that may be
ABI-skewed against the simulator it is talking to. Instead PX4 is built with
`CMAKE_PREFIX_PATH` pointed at the vendored Gazebo, so the bridge and the simulator are by
construction the same build.

**PX4's `Tools/setup/ubuntu.sh` is not used.** It installs the NuttX cross-toolchain and that
second Gazebo. SITL needs neither. `docker/scripts/px4_deps.sh` installs only what the host
build actually requires.

**The GeographicLib geoid dataset is installed at build time.** Without it MAVROS refuses to
start, and it would otherwise be the first error message every student sees.

**YOLO weights are baked into the image.** A lab must never begin with thirty people
downloading the same file over conference wifi.

**numpy stays on 1.x, deliberately.** ROS 2 Jazzy is built against the Debian numpy 1.26.
Installing `ultralytics` without a constraint makes pip resolve numpy 2.x, which does two bad
things: it cannot uninstall the dpkg-owned numpy (`RECORD file not found`), and if it could, it
would break `cv_bridge` at import — i.e. every perception lab. A constraint file pins it, and a
build-time import guard fails the build rather than the class.

**torch comes from the CPU index.** The default PyPI wheel pulls `cuda-toolkit`, `cudnn`,
`cublas` and `triton` — roughly 3 GB that most student laptops cannot use. YOLO11n on CPU is
fast enough for every lab. The GPU image is the same Dockerfile with `TORCH_VARIANT=cu128`,
tagged `drone-course-sim:jazzy-gpu`; `build.sh` picks it when Docker can use an NVIDIA GPU, and
the build fails if the torch it installed is not the variant it asked for.

**GPU detection asks Docker, not the driver.** `docker/gpu.sh`, shared by `install.sh`,
`build.sh` and `run.sh`, runs `docker run --gpus all ... true`. `nvidia-smi` alone says nothing
about the Container Toolkit, and `docker info` does not list a runtime on Docker Desktop or
CDI-only setups. A GPU that the driver sees but Docker cannot use is reported as such — it is
the most fixable of the three cases.

**GPU rendering is set by `course sim`, not container-wide.** Passing the GPU through is not
enough: EGL picks Mesa, fails, and Gazebo falls back to software rendering — 0.38 real-time
factor instead of 1.00 while recording the course media (spike note 38). `course sim` points EGL and GLX at the NVIDIA vendor when the container has it,
and at Mesa's `d3d12` driver under WSL2. It is scoped to the simulator because forcing the NVIDIA
GLX vendor on RViz and QGroundControl on the browser desktop has not been tested.

**The ground is textured, and that is not decoration.** PX4's stock `ground_plane` is one
untextured grey quad. Under it, an aircraft translating at 4 m/s renders as a *static image*,
so the first question in every follow lab becomes "is it even moving?". It is also out of
distribution for a detector trained on photographs. The course world is a desert with a road
(`models/course_desert`): `course test` reports a best confidence of **0.74** on the parked
pickup, and a moving car stays on asphalt with sand and scrub either side, which is what a real
one does. The marker posts beside the road stand every 50 m (25 m on the circuit), so ground
speed can be read off a video frame. `course sim field` starts the earlier grass field
(`models/course_ground`), where the same test reports 0.90.

**The container user is uid 1000, and `run.sh` checks.** The shared volume is a bind mount and
keeps the host's numeric owner. A mismatch makes it read-only to the container user and fails
*silently* — `course init` succeeds, and the first `colcon build` dies on a permission error
with nothing to connect it to the cause. See spike note 35.

**`pip` uses `--break-system-packages`.** Ubuntu 24.04 enforces PEP 668. Inside a container
that is the right trade: the alternative is a virtualenv that every student then has to
remember to activate in every terminal.

---

## Repository layout

```
docker/
  Dockerfile              the image; every lab-breaking condition is guarded here
  scripts/course          the course CLI (see below)
  scripts/px4_deps.sh     PX4 SITL build dependencies
  scripts/entrypoint.sh   sources ROS, PX4 paths and the student workspace
models/                   the course aircraft, gimbal, ground target and ground
  course_ground/          textured field; make_ground.py regenerates it
  course_desert/          the desert and its roads; make_desert.py regenerates it
worlds/course_world.sdf   the course world (desert)
worlds/field_world.sdf    the earlier grass field: `course sim field`
px4/airframes/            the course airframe, with the SITL-only parameters
ros2_ws/src/
  drone_course_sim/       given infrastructure: bridges, TF, detector, gimbal,
                          route driver, scoring. Pre-built into the image
exercises/
  INTERFACES.md           the frozen interface contract. Read this first
  skeletons/              what `course new` installs -- GENERATED, do not edit
  solutions/              the reference solutions; edit these
  readmes/                per-lab instructions, copied into each skeleton
  make_skeletons.py       regenerates the skeletons from the solutions
docs/
  prework.md              what students do before Day 1
  troubleshooting.md      indexed by the error message they will actually see
  hardware-checklist.md   bench and field checks for the real aircraft
  field-procedure.md      roles, limits, abort criteria for the flight session
  syllabus.md             the fellowship-facing description
  rubric.md               how the capstone is marked, student-facing
  report-template.md      the capstone report students fill in
  spike-notes.md          every gotcha and what it cost. Read before debugging
tools/
  lookangle_rig/rig.py    measures detector confidence vs look angle, on a
                          static rig -- this is where the flight geometry
                          comes from, so re-run it before changing that
  media/                  a clean Gazebo GUI and the capture script that makes
                          every screenshot and clip in the slides
install.sh                host-side setup
run.sh                    start / re-enter the container
PROGRESS.md               build status and session handoff
```

**The skeletons are generated, never hand-maintained.** Two copies of a file with different
bodies is how a lab ends up with a skeleton that cannot become the solution it is graded
against, and nobody notices until the class. Edit `exercises/solutions/`, then run
`python3 exercises/make_skeletons.py`; the image build runs it too and fails if it drifts.

## The course CLI

Everything a student needs is one command.

| Command | What it does |
|---|---|
| `course doctor` | Verifies the whole stack. Start here when anything looks wrong |
| `course init` | Creates the workspace in the shared volume |
| `course sim` | PX4 SITL + Gazebo with the course aircraft |
| `course bringup [N]` | MAVROS, the gz bridges, TF, the detector, the target route on tier N. Refuses to start a second copy |
| `course stop [--all]` | Puts the stack down and checks nothing survived; `--all` stops the simulator too |
| `course verify` | Asserts `map -> base_link -> camera_optical_frame` is correct |
| `course test` | Eight end-to-end checks: camera, detector, target, blackout |
| `course new lab4` | Scaffolds a lab skeleton into the shared volume. Never overwrites |
| `course solution 4` | Installs the reference alongside, as a separate package |
| `course score [N] [S]` | Grades a running mission against Gazebo ground truth: tier N, S seconds |
| `course rviz` | RViz with the course layout already configured |
| `course qgc` | QGroundControl |
| `course desktop` | Browser desktop, for machines with no working X11 |
| `course log` | Copies the newest PX4 log somewhere the host can reach |

## Building it yourself

```bash
cd docker && make build
```

Students should **pull** rather than build — the build takes a while.

**Disk**: about 3.7 GB to download, but roughly **14 GB on disk** once unpacked. Tell students
to have the space free before the first session.

# Lab 5 — Track and follow

**Where this goes:** `~/shared_volume/ros2_ws/src/lab5_follow/`.
`course new lab5` put it there.

**What you write:** four TODOs in two files.

| File | TODO | What to do |
|---|---|---|
| `scripts/target_tracker.py` | 1 | Predict step |
| | 2 | Update step, with a gate |
| `scripts/follow_guidance.py` | 1 | Compute the standoff reference point |
| | 2 | Apply the safety limits |

`target_tracker.py` is a 4-state constant-velocity Kalman filter on the ground plane.
`follow_guidance.py` computes the standoff reference and sends it with a velocity feedforward.

Search each file for `TODO`. Edit only between the `ADD YOUR CODE BELOW` and
`END OF YOUR CODE` lines; each of those regions starts with a
`raise NotImplementedError(...)` line that you delete. Everything else is given.

## What it must do

`target_tracker` subscribes to `/target/estimate` from Lab 4 and publishes `/target/track`
(`nav_msgs/Odometry`, frame `map`) with position **and velocity**. It must keep publishing
while it coasts through a dropout, and it must stop when coasting has gone on too long.

`follow_guidance` subscribes to `/target/track` and `/mavros/local_position/pose`, and
publishes `/mavros/setpoint_raw/local` (`mavros_msgs/PositionTarget`) with position **plus a
velocity feedforward**.

```
p_des = p_T − d · v̂_T + h · ẑ
v_cmd = v_T + K_p (p_des − p_drone)
```

**Half of that second line is computed inside the autopilot.** You send `p_des` as the position
setpoint and `v_T` as the velocity *feedforward*; PX4 supplies the `K_p (p_des − p_drone)` term
itself, with its own gain `MPC_XY_P` (0.95 by default — read it with
`ros2 param get /mavros/param MPC_XY_P`). Send your own proportional term in the velocity field
as well and the loop gain roughly doubles: measured, the aircraft ran 5 m past a stationary
target, put it behind the camera, and lost it.

## Run it

Four terminals, each opened with `./run.sh`. Start your code *before* you switch to
Offboard: PX4 only accepts Offboard while setpoints are already arriving.

```bash
# terminal 1: the simulator
course sim

# terminal 2: the car and the rest of the ROS 2 side
course bringup tier:=1

# terminal 3: Lab 4 (eyes) and Lab 5 (filter and guidance)
cd ~/shared_volume/ros2_ws && colcon build --packages-select lab4_perception lab5_follow
source install/setup.bash
ros2 launch lab4_perception lab4.launch.py &
ros2 launch lab5_follow lab5.launch.py

# back in terminal 1, at the PX4 prompt: take off to 12 m, then hand over to your code
pxh> param set MIS_TAKEOFF_ALT 12
pxh> commander takeoff
pxh> commander mode offboard
```

The drone moves to 18 m behind the car and follows it. To stop, type `commander mode
auto:loiter` (it hovers) or `commander land` in terminal 1.

## Acceptance test: the feedforward experiment

This is the measurement the lab exists for. Fly the same tier-1 run twice, once with each
setting (Ctrl-C the Lab 5 launch, start it again, and switch to Offboard again):

```bash
ros2 launch lab5_follow lab5.launch.py feedforward:=false
ros2 launch lab5_follow lab5.launch.py feedforward:=true
```

and score each, in a fifth terminal, once the drone is following:

```bash
course score 1 90
```

Compare the **mean error** on the "Time on station" line. Without the feedforward the drone
trails about `v_T / MPC_XY_P` behind where it should be: about 3.2 m behind a 3 m/s car. With
it, most of that lag goes away. Report both numbers; "it looked better" is not a result.

The default geometry is 12 m altitude and 18 m standoff — a 34° look-down. That angle was chosen
by the **detector**, not by the geometry: measured confidence is 0.51 at 40° down, 0.27 at 50°,
and nothing at all past 60°, because the photos the detector was trained on show almost no
vehicles from above.
Flying at a shallower angle is less accurate (the along-range error is stretched by
`1/sin θ`) but keeps the detections coming. A fix you never get is worth nothing.

Then try tier 3, which blacks the detector out on a schedule:

```bash
course bringup tier:=3
```

Your filter should coast through the gap and the aircraft should keep flying a sensible
reference. If the track dies the instant detections stop, your predict step is wrong.

## The three things that will bite you

**A stopped target has no heading.** `v̂_T` is `v_T/|v_T|` and `|v_T|` goes to zero. Keep the
last valid heading and use it while the target is stopped; do not divide by a speed near
zero. This happens on every tier-2 run.

And when you have never had a heading at all, hold the bearing you are already on at distance
`d` — do **not** sit directly overhead. Looking straight down, the detector does not
recognise the vehicle:
measured, detections went to zero while the aircraft hovered over a truck in plain sight.

**R must come from the measurement, not from a constant.** Lab 4 publishes a real covariance;
use it. A filter told the measurement is better than it is will chase noise, and told it is
worse will ignore the measurement and drift. Both look like bad tuning and neither is.

**Safety goes last.** Apply the clamps *after* the guidance law and let them overrule it.
Scaling `vx` and `vy` together matters: clamping them independently changes the direction of
travel as well as its magnitude.

## Going further

Turn the gate off (set `gate_chi2` very large) and publish a false detection somewhere across the field. Watch
what one bad measurement does to a filter with no gate.

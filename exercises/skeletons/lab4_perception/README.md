# Lab 4 — See the target

**Where this goes:** `~/shared_volume/ros2_ws/src/lab4_perception/`.
`course new lab4` put it there.

**What you write:** five TODOs in two files.

| File | TODO | What to do |
|---|---|---|
| `scripts/target_locator.py` | 1 | Turn the detection's centre pixel into a unit ray |
| | 2 | Intersect the ray with the ground plane |
| | 3 | How large is the error? (step 3 in the slides) |
| `scripts/gimbal_pointer.py` | 1 | Turn the pixel offsets into angle errors |
| | 2 | Run a PID on each axis |

Search each file for `TODO`. Edit only between the `ADD YOUR CODE BELOW` and
`END OF YOUR CODE` lines; each of those regions starts with a
`raise NotImplementedError(...)` line that you delete. Everything else is given.

## What it must do

`target_locator` subscribes to `/detections` and `/camera/camera_info`, turns the best
detection's centre pixel into a ray, finds where that ray meets the ground, and publishes the
result on `/target/estimate` (`geometry_msgs/PoseWithCovarianceStamped`, frame `map`) together
with how large its error is (the covariance), plus an ellipse on `/target/estimate_ellipse` for
RViz.

`gimbal_pointer` subscribes to `/detections`, converts the pixel error to an angle error, runs
a PID, and publishes a rate on `/gimbal/cmd/rate` (`geometry_msgs/Vector3Stamped`, rad/s,
`x`=roll `y`=pitch `z`=yaw). Roll is not commandable — the A8 mini stabilises it and does not
take it as an input.

## Run it

Four terminals, each opened with `./run.sh`:

```bash
# terminal 1: the simulator. Wait for "Ready for takeoff!", then take off to 12 m:
course sim
pxh> param set MIS_TAKEOFF_ALT 12
pxh> commander takeoff

# terminal 2: the car and the rest of the ROS 2 side
course bringup tier:=1

# terminal 3: your code
cd ~/shared_volume/ros2_ws && colcon build --packages-select lab4_perception
source install/setup.bash
ros2 launch lab4_perception lab4.launch.py

# terminal 4: watch it
course rviz
```

The drone hovers at 12 m; your `gimbal_pointer` keeps the camera on the car and your
`target_locator` places it on the ground.

## Acceptance test

In a fifth terminal:

```bash
ros2 topic hz /target/estimate        # a few Hz while the car is in view
course score 1 60                     # 60 s against the simulator's true positions
```

**Estimation quality** should be worth most of its 20 points; the rest of the score needs
Lab 5. Expect errors of 1–2 m when the car is close and up to about 4 m when it is far away
(measured: median 3.7 m while hovering and the tier-1 car drives up to 40 m away). Most of that
is not yours to fix: see the yaw note below.

In RViz the ellipse should sit on the car, and it should stretch *along* the line of sight
when the camera looks down at a shallow angle. If it stays circular, TODO 3 is not done.

## The four things that will bite you

**Use the optical frame, not the camera link frame.** `K^-1 [u, v, 1]^T` produces a ray in
`camera_optical_frame` (z forward, x right, y down). On this gimbal, `camera_link`'s +x points
*backwards*. Read `msg.header.frame_id` and pass it to the TF lookup; never hard-code a frame
name you did not read.

**Look the transform up at the image's timestamp.** `msg.header.stamp`, not
`rclpy.time.Time()`. The gimbal reports at 50 Hz and the image lands 50–150 ms later; during a
30 °/s turn that is 3° of pointing error, which is 1.1 m on the ground at the capstone's
21.5 m range, and nothing tells you it went wrong. Try it the wrong way once and measure the
difference.

**λ is the slant range, for free.** Because the ray has length 1, the scale factor
that puts it on the ground *is* `R_slant`. The error model `σ_pos ≈ R_slant · σ_angle` then
needs no extra geometry.

**The error is not circular.** An angular error along the line of sight lands on the ground
stretched by `1/sin θ`; the same error across it is not stretched. At the capstone's 34°
look-down that is a factor of 1.8. A filter told the error is circular will trust the
along-range direction 1.8 times more than it should.

## Three more things that are true, and measured

**The box centre is not the footprint.** A detection box is centred on the vehicle's body, about
half its height above the ground it stands on, so a ray aimed at it lands too far away.
At 15 m and 45° that was 0.6 m of a 1.2 m total error, and it does not average out. The skeleton
intersects the plane at `ground_z + target_height/2` for you; the parameter is there so you can
turn it off and measure the difference.

**Most of your remaining error is the vehicle's yaw, and you cannot fix it.** EKF2's yaw in this
simulator settles 5–6° away from truth — reproducible with stock PX4 and the stock world, so it
is not your bug and not the course's. A yaw error rotates the bearing ray about the vertical, so
it lands about `0.1 × ground range` to one side: 1.6 m at the capstone geometry, more than the
gimbal, the pixel and the box centre combined. The same is true on the real aircraft, where the compass is the weakest sensor on board.

**Measure the gimbal's sign convention, do not guess it.** Command a rate, watch which way the
box moves, write the answer down. Guessing costs an hour and looks like a broken control loop:
on this gimbal, +0.25 rad/s for 2 s moves it +23.5° and moves the image content **353 px left**,
so positive yaw pulls the image left and a target right of centre needs *positive* yaw. The
skeleton has `yaw_sign` and `pitch_sign` as parameters for exactly this reason.

## Going further

Mini-project 1 in the course notes: plot the position error against altitude and look angle,
and check it really does follow `R_slant · σ_angle`. Then do the same for detection *confidence*
against look angle, and notice that the two curves disagree about where you should fly.

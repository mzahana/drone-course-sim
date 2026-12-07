# Capstone — follow a moving ground target

**Where this goes:** `~/shared_volume/ros2_ws/src/capstone_follow/`.
`course new capstone` put it there.

**What you write:** `scripts/mission_manager.py` — TODO 1 to TODO 3, the state machine
transitions. Everything else you already built in Labs 4 and 5.

| TODO | What to do |
|---|---|
| 1 | In SEARCH, sweep the gimbal and switch to FOLLOW on a track |
| 2 | In FOLLOW, switch to LOST when the track is lost |
| 3 | In LOST, scan, then return home |

Search the file for `TODO`. Edit only between the `ADD YOUR CODE BELOW` and
`END OF YOUR CODE` lines; each of those regions starts with a
`raise NotImplementedError(...)` line that you delete.

```
IDLE → TAKEOFF → SEARCH → FOLLOW → LOST → RTL
                    ↑________|        |
                             |________|   reacquired
```

## What it must do

The aircraft takes off, finds the target, follows it at a fixed standoff and altitude while
keeping it in the camera frame, and breaks off safely when it loses it.

`mission_manager` is the **only** node that arms the aircraft, the only one that asks for a
mode, and the only one that decides whether guidance is allowed to drive. While `FOLLOW` is
active, `follow_guidance` owns `/mavros/setpoint_raw/local` and the mission manager publishes
nothing to it. Two nodes publishing on one setpoint topic would send conflicting
setpoints.

It publishes its state on `/mission/state` (`std_msgs/String`, one of `TAKEOFF`, `SEARCH`,
`FOLLOW`, `LOST`, `RTL`) and gates guidance with `/guidance/enable` (`std_msgs/Bool`).

## Run it

```bash
course sim                                   # 1
course bringup tier:=2                       # 2
                                             # 3
cd ~/shared_volume/ros2_ws
colcon build --packages-select lab4_perception lab5_follow capstone_follow
source install/setup.bash
ros2 launch capstone_follow capstone.launch.py score:=true duration:=180.0 tier:=2
```

**The tier appears twice on purpose, and they are not the same dial.** `course bringup tier:=2`
chooses the **route the target drives**. The `tier:=2` on the capstone launch only reaches the
**scoring node**, where it labels the report. Set one and forget the other and nothing complains:
the run completes and the numbers look plausible. The route now announces itself on
`/target/route_tier`, so the scorer prints a warning and grades what the target actually did —
but read the warning if it appears, because a tier-1 route scored as tier 3 is not your result.

## How it is scored

`course score` (or `score:=true` above) runs the scoring node against Gazebo ground truth and
writes `/tmp/score.json`.

| Criterion | Weight | What it measures |
|---|---|---|
| Time on station | 30 | Fraction of the flight within tolerance of the standoff point, recomputed from ground truth |
| Estimation quality | 20 | RMS error of your estimate against truth, scaled by how much of the run you actually had an estimate |
| Kept in the camera frame | 20 | Fraction of samples where truth projects inside the image |
| Robustness | 15 | No altitude-floor or geofence violation; the estimate survives the blackout |
| Code, reproducibility, report, demo | 15 | Marked by hand |

Graded at tiers 1 to 3, so a team that only closes the loop on a straight-line target still
scores meaningfully. Run all three and report all three.

The "on station" tolerance is 8 m, deliberately wider than the roughly 3.5 m of estimation error
no team can remove (most of it the simulator's own 5° yaw bias). A tighter tolerance would grade
you on the simulator's compass rather than on your work.

**What the reference solution scores**, over 180-second runs (mean of 2 runs at tiers 0–1, 5 at
tiers 2–3: 70.4–75.1 and 66.0–72.8), so you know what good looks like:

| tier | on station | estimate RMS | kept in frame | automated total |
|---|---|---|---|---|
| 0 stationary | 100% | 1.1 m | 100% | 85.0 / 85 |
| 1 out and back | 42% | 1.4 m | 100% | 67.5 / 85 |
| 2 corners and stops | 65% | 1.8 m | 98% | 73.0 / 85 |
| 3 plus blackouts | 61% | 2.5 m | 95% | 69.5 / 85 |

Tier 1 scores *lower than tier 2*, which is not a mistake: its 180° U-turns swing the standoff
point through a wider arc, faster, than tier 2's 90° corners at half speed. Tier 3 has the worst
estimate (2.5 m) — a blackout is the one thing a filter cannot see through,
only coast through.

Beating these numbers is possible, and saying by how much belongs in your report.

## Rules

**Nothing that flies may read `/target/ground_truth` or `/drone/ground_truth`.** They do not
exist on the real aircraft. A mission that subscribes to one works perfectly in simulation and
cannot be transferred — which is exactly the failure this course is built to make visible. The
scoring script reads them; your code does not. A submission that subscribes to either from a
node that flies scores **zero on the automated 85**, whatever the script printed at the time.

**One command must reproduce your result.** A launch file, and a README saying which tier and
how long. "It worked on my machine last night" is not a submission.

## Going further

The same launch file, with the same nodes, runs on the real aircraft: add `real:=true`. That
uses the real clock, never arms or asks for Offboard by itself (the safety pilot takes off and
flips the switch), and applies the field limits: 5 m/s, a 10 m floor and a 50 m geofence. Only
the camera source, the gimbal driver and the autopilot link change, and all three are behind
topic names you never touch.

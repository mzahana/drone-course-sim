#!/usr/bin/env python3
"""Drive the ground target along the road.

The route is the course's difficulty dial. Each tier isolates one thing the
students' follower has to cope with:

 -1  idle                 publishes nothing, so something else can drive the
                         target. Used by the scenario test and by anyone who
                         wants manual control.
  0  stationary           does the loop close at all
  1  laps of the circuit  straights for the steady-state lag lesson -- the
                         velocity feedforward result -- and four corners a lap
  2  plus a stop          the car stops at the stop line every lap: its
                         heading is no longer defined, and it pulls away again
  3  tier 2 plus blackouts  prediction and graceful degradation

The car drives the CIRCUIT, a two-lane road beside the take-off pad (see
models/course_desert/make_desert.py, which draws the road and writes the lane
this node follows to config/road_circuit.csv). It stays in its lane: pure
pursuit on the car's own pose, aiming a little way down the lane. The circuit
is bounded on purpose -- a target driving away forever is out of detection
range in seconds -- and lies within 80 m of the pad, inside the follower's
geofence.

`road:=highway` drives the 1.9 km highway instead, for demonstrations at road
speed (speed:=16.67 is 60 km/h; raise max_lat_accel too). It is not scored.

Speed. The car drives at `speed`, slows for corners so its sideways
acceleration stays under `max_lat_accel` (v = sqrt(a / curvature)), and brakes
in time for them and for the stop line. What is published is also limited to
max_accel. The Gazebo velocity controller applies a command at once, so without
the limit the car went from rest to 3 m/s in one 50 ms tick (about 6 g).
Nothing on wheels does that, and it is an unfair test of a tracker whose model
is "speed changes slowly". Measured before the limit: the car set off just
after FOLLOW began, the reference tracker's gate rejected every measurement for
the next 5 s and the track was dropped.

Tier 3 drives /detector/blackout directly, so the detector goes blind on a
schedule rather than a student having to stage it by hand.

The target is commanded in its own body frame: linear.x forward, angular.z yaw
rate. That is what a car does.
"""
import csv
import math
import os

import rclpy
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Float64, Int32

STEP = 0.5    # m between lane points in config/road_*.csv


class TargetRoute(Node):
    def __init__(self):
        super().__init__("target_route")
        self.declare_parameter("tier", 1)
        self.declare_parameter("road", "circuit")       # or "highway"
        self.declare_parameter("speed", 3.0)            # m/s on the straights
        self.declare_parameter("max_lat_accel", 0.3)    # m/s^2: 2.1 m/s in a 15 m corner
        self.declare_parameter("max_accel", 2.0)        # m/s^2, speeding up and braking
        self.declare_parameter("stop_seconds", 5.0)     # at the stop line, tier 2+
        # The target waits for the aircraft to be AIRBORNE, and only then
        # counts start_delay.
        #
        # A fixed delay from this node's start does not work, and the way it
        # fails is invisible. The route starts when `course bringup` runs; the
        # student then builds a workspace, reads an error, builds again, and
        # launches the mission four minutes later. By then the target has
        # driven away and the run scores like a follower that failed, when it
        # never had anything to follow. Measured, before this was fixed: tier 2
        # spent 90 of its 180 scored seconds in SEARCH and scored 25.4/85.
        self.declare_parameter("start_altitude", 5.0)    # m, aircraft airborne
        self.declare_parameter("start_delay", 5.0)       # s, after that
        # Blackout period. It is deliberately not a whole fraction of a lap,
        # so each blackout lands somewhere different: on a straight, in a
        # corner, braking for the stop and pulling away. A period close to the
        # lap puts every blackout on the same spot.
        self.declare_parameter("blackout_every", 35.0)
        self.declare_parameter("blackout_length", 3.0)
        g = lambda n: self.get_parameter(n).value
        self.tier = int(g("tier"))
        self.speed = float(g("speed"))
        self.lat = float(g("max_lat_accel"))
        self.max_accel = float(g("max_accel"))
        self.stop_s = float(g("stop_seconds"))
        self.start_altitude = float(g("start_altitude"))
        self.start_delay = float(g("start_delay"))
        self.bo_every = float(g("blackout_every"))
        self.bo_len = float(g("blackout_length"))

        # The lane: x, y, |curvature|, stop flag, every STEP metres round a lap.
        path = os.path.join(get_package_share_directory("drone_course_sim"),
                            "config", f"road_{g('road')}.csv")
        with open(path) as f:
            rows = list(csv.reader(line for line in f if not line.startswith("#")))[1:]
        self.lane = [(float(x), float(y)) for x, y, _, _ in rows]
        self.vmax = [math.sqrt(self.lat / float(k)) if float(k) > 0 else math.inf
                     for _, _, k, _ in rows]
        self.stops = [i for i, r in enumerate(rows) if r[3] == "1"]

        self.car = None          # (x, y, yaw), from the car's own odometry
        self.i = None            # index of the lane point nearest the car
        self.v = 0.0             # speed actually published (rate-limited)
        self.stopped_at = None   # time the car came to rest at a stop line
        self.done = None         # the stop line last stopped at

        self.pub = self.create_publisher(Twist, "/target/cmd_vel", 10)
        self.pub_bo = self.create_publisher(Float64, "/detector/blackout", 10)

        # Announce which tier is actually being driven, latched, so anything
        # that joins later still sees it.
        #
        # This exists because the tier is set in two places that look like one:
        # `course bringup tier:=N` chooses the ROUTE, and the capstone launch's
        # own tier:= argument only configures the SCORER. Set one and not the
        # other and everything runs, nothing warns, and four tiers of results
        # come back identical -- which is exactly how this was discovered. The
        # scoring node compares what it was told against what is published here
        # and says so out loud when they disagree.
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                         reliability=ReliabilityPolicy.RELIABLE)
        self.pub_tier = self.create_publisher(Int32, "/target/route_tier", qos)
        self.pub_tier.publish(Int32(data=self.tier))

        # The car's own pose, to steer by. And the aircraft's, used ONLY to
        # know when to set off. Nothing that flies may read either topic; the
        # target is scenery, not a competitor.
        self.airborne_at = None
        self.create_subscription(Odometry, "/target/ground_truth", self._car, 10)
        self.create_subscription(Odometry, "/drone/ground_truth", self._drone, 10)

        self.t = 0.0
        self.dt = 0.05
        self.last_blackout = 0.0
        self.create_timer(self.dt, self.update)
        self.get_logger().info(
            f"target route tier {self.tier} on the {g('road')} "
            f"({len(self.lane) * STEP:.0f} m a lap)")

    def _t_start(self):
        """The simulated time at which the route began moving."""
        return (self.airborne_at or 0.0) + self.start_delay

    def _car(self, msg: Odometry):
        q = msg.pose.pose.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        self.car = (msg.pose.pose.position.x, msg.pose.pose.position.y, yaw)

    def _drone(self, msg: Odometry):
        if self.airborne_at is None and msg.pose.pose.position.z > self.start_altitude:
            self.airborne_at = self.t
            self.get_logger().info(
                f"aircraft above {self.start_altitude:.0f} m -- target sets off in "
                f"{self.start_delay:.0f} s")

    def _nearest(self, x, y):
        """Index of the lane point nearest the car. After the first call only a
        short stretch around the last one is searched, so it cannot jump."""
        n = len(self.lane)
        window = range(n) if self.i is None else [(self.i + k) % n for k in range(-10, 60)]
        return min(window, key=lambda j: (self.lane[j][0] - x) ** 2 + (self.lane[j][1] - y) ** 2)

    def _target_speed(self, to_stop):
        """The fastest speed from which the car can still slow down in time
        for every corner in the stretch ahead, and for the stop line."""
        n = len(self.lane)
        v = self.speed
        ahead = int((self.speed ** 2 / (2 * self.max_accel) + 10.0) / STEP)
        for k in range(ahead):
            v = min(v, math.sqrt(self.vmax[(self.i + k) % n] ** 2
                                 + 2 * self.max_accel * k * STEP))
        if to_stop is not None:
            # Brake at half the limit, so the rate limit never makes it late.
            v = min(v, math.sqrt(self.max_accel * max(0.0, to_stop - 0.5)))
        return v

    def update(self):
        self.t += self.dt

        if self.tier < 0:
            return               # idle: someone else owns /target/cmd_vel

        if (self.tier == 0 or self.car is None or self.airborne_at is None
                or self.t < self._t_start()):
            self.pub.publish(Twist())     # parked, or waiting for the aircraft
            return

        x, y, yaw = self.car
        self.i = self._nearest(x, y)

        # Stop lines (tier 2+): come to rest on the next one, wait, and go.
        # The one just stopped at re-arms once the car is well past it.
        to_stop = None
        if self.stops and self.tier >= 2:
            n = len(self.lane)
            lap = n * STEP
            ahead = {j: (j - self.i) % n * STEP for j in self.stops}   # m to each line
            if self.done is not None and 20.0 < lap - ahead[self.done] < 40.0:
                self.done = None
            pending = [j for j in self.stops if j != self.done]
            if pending:
                # just past a line still counts as on it
                j = min(pending, key=lambda j: 0.0 if ahead[j] > lap - 3.0 else ahead[j])
                to_stop = 0.0 if ahead[j] > lap - 3.0 else ahead[j]
                if to_stop < 1.0 and self.v == 0.0:
                    if self.stopped_at is None:
                        self.stopped_at = self.t
                    elif self.t - self.stopped_at >= self.stop_s:
                        self.done, self.stopped_at, to_stop = j, None, None

        step = self.max_accel * self.dt
        self.v += max(-step, min(step, self._target_speed(to_stop) - self.v))
        if self.v < 0.05:
            self.v = 0.0

        # Pure pursuit: the arc through the car and a point down the lane.
        ld = max(4.0, self.v)                       # metres: about one second ahead
        gx, gy = self.lane[(self.i + int(ld / STEP)) % len(self.lane)]
        alpha = math.atan2(gy - y, gx - x) - yaw
        alpha = math.atan2(math.sin(alpha), math.cos(alpha))
        cmd = Twist()
        cmd.linear.x = self.v
        cmd.angular.z = 2.0 * self.v * math.sin(alpha) / ld
        self.pub.publish(cmd)

        # The first blackout comes one full period AFTER the target sets off,
        # not on the same tick. A blackout tests coasting on a velocity
        # estimate; at set-off the tracker has only ever seen a parked car, so
        # it coasts at zero speed while the car drives out of frame, and the
        # run fails in a way no follower can avoid. Measured that way: 19.1/85.
        if (self.tier >= 3 and self.t >= self._t_start() + self.bo_every
                and self.t - self.last_blackout >= self.bo_every):
            self.last_blackout = self.t
            self.pub_bo.publish(Float64(data=self.bo_len))
            self.get_logger().info(f"t={self.t:.0f}s: detector blackout {self.bo_len}s")


def main():
    rclpy.init()
    node = TargetRoute()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()

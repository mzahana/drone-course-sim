#!/usr/bin/env python3
"""Drive the ground target round the desert road (worlds/desert_world.sdf).

The tier routes (target_route_node.py) are open loop: speed and turn rate
against the clock. That is fine on an open field and useless on a road, where
the car has to stay in its lane for laps at a time, through every speed-up and
slow-down. So this driver steers: pure pursuit on the car's own ground truth,
aiming at a point LOOKAHEAD seconds down the lane.

The lane is the stadium make_desert.py draws: straights along y at x = x0 and
x0 + 2 r, half circles of radius r between them, driven clockwise. The defaults
here are make_desert.py's LANE_* numbers; change one, change both.

The car holds still until the aircraft is airborne, then sets off after
start_delay, exactly as the tier routes do. It reads only its OWN pose; nothing
that flies may read /target/ground_truth.

    ros2 run drone_course_sim road_route_node.py --ros-args -p speed:=16.67
"""
import math

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node


class RoadRoute(Node):
    def __init__(self):
        super().__init__("road_route")
        self.declare_parameter("speed", 16.67)        # m/s; 16.67 is 60 km/h
        self.declare_parameter("max_accel", 2.5)      # m/s^2
        self.declare_parameter("lookahead", 1.0)      # s of travel; never under 6 m
        self.declare_parameter("lane_x0", 15.0)       # make_desert.py LANE_X0
        self.declare_parameter("lane_r", 150.0)       # make_desert.py LANE_R
        self.declare_parameter("lane_l", 500.0)       # make_desert.py LANE_L
        self.declare_parameter("start_altitude", 5.0)
        self.declare_parameter("start_delay", 5.0)
        p = lambda n: float(self.get_parameter(n).value)
        self.speed, self.max_accel, self.look = p("speed"), p("max_accel"), p("lookahead")
        self.x0, self.r, self.h = p("lane_x0"), p("lane_r"), p("lane_l") / 2.0
        self.cx = self.x0 + self.r
        self.start_alt, self.start_delay = p("start_altitude"), p("start_delay")

        self.car = None             # (x, y, yaw)
        self.airborne_at = None
        self.t = 0.0
        self.v = 0.0
        self.dt = 0.05
        self.pub = self.create_publisher(Twist, "/target/cmd_vel", 10)
        self.create_subscription(Odometry, "/target/ground_truth", self._car, 10)
        self.create_subscription(Odometry, "/drone/ground_truth", self._drone, 10)
        self.create_timer(self.dt, self.update)
        self.get_logger().info(f"road route: {self.speed * 3.6:.0f} km/h, "
                               f"lap {4 * self.h + 2 * math.pi * self.r:.0f} m")

    def _car(self, msg):
        q = msg.pose.pose.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        self.car = (msg.pose.pose.position.x, msg.pose.pose.position.y, yaw)

    def _drone(self, msg):
        if self.airborne_at is None and msg.pose.pose.position.z > self.start_alt:
            self.airborne_at = self.t
            self.get_logger().info(f"aircraft airborne -- car sets off in {self.start_delay:.0f} s")

    def lane_point(self, x, y, ahead):
        """The point `ahead` metres down the lane from the lane point nearest (x, y).

        Clockwise: north up the west straight, east round the north turn,
        south down the east straight, west round the south turn.
        """
        # Nearest point, as distance s along the lane from the west straight's
        # south end. Straights first, then the turn the car is in.
        L, r = 2 * self.h, self.r
        turn = math.pi * r
        if abs(y) <= self.h:
            s = (y + self.h) if x < self.cx else (L + turn + self.h - y)
        elif y > self.h:
            a = math.atan2(y - self.h, x - self.cx)            # pi .. 0 going round
            s = L + (math.pi - a) * r
        else:
            a = math.atan2(y + self.h, x - self.cx)            # 0 .. -pi going round
            s = 2 * L + turn - a * r
        s = (s + ahead) % (2 * L + 2 * turn)
        if s < L:
            return self.x0, s - self.h
        s -= L
        if s < turn:
            a = math.pi - s / r
            return self.cx + r * math.cos(a), self.h + r * math.sin(a)
        s -= turn
        if s < L:
            return self.cx + r, self.h - s
        a = -(s - L) / r
        return self.cx + r * math.cos(a), -self.h + r * math.sin(a)

    def update(self):
        self.t += self.dt
        if (self.car is None or self.airborne_at is None
                or self.t < self.airborne_at + self.start_delay):
            self.pub.publish(Twist())
            return
        x, y, yaw = self.car
        self.v += max(-self.max_accel * self.dt,
                      min(self.max_accel * self.dt, self.speed - self.v))
        ld = max(6.0, self.look * self.v)
        gx, gy = self.lane_point(x, y, ld)
        # Pure pursuit: the arc through the car and the goal point.
        alpha = math.atan2(gy - y, gx - x) - yaw
        alpha = math.atan2(math.sin(alpha), math.cos(alpha))
        cmd = Twist()
        cmd.linear.x = self.v
        cmd.angular.z = 2.0 * self.v * math.sin(alpha) / ld
        self.pub.publish(cmd)


def main():
    rclpy.init()
    node = RoadRoute()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()

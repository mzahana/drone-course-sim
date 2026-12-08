#!/usr/bin/env python3
"""Lab 5 reference solution, part 2 -- the follow guidance law, with safety
limits.

Your tasks:
    TODO 1  Compute the standoff reference point
    TODO 2  Apply the safety limits
Search this file for 'TODO' -- you only need to edit between the
ADD YOUR CODE BELOW / END OF YOUR CODE lines.

The guidance law:

    p_des = p_T - d * v_hat_T + h * z_hat
    v_cmd = v_T + Kp * (p_des - p_drone)

    p_T, v_T   target position and velocity (from /target/track)
    v_hat_T    unit vector along the target's velocity (its heading)
    d, h       standoff distance behind the target, and altitude (m)
    z_hat      unit vector pointing up
    p_drone    the aircraft's position

So the reference point p_des is d metres behind the target and h metres up.

Kp is PX4's own position gain, MPC_XY_P: this node does not use one.

Velocity feedforward: with only the Kp term, following a target that moves
at constant speed leaves a constant lag of e_ss = v_T / Kp. Adding v_T to
the command removes that lag. PX4 computes the Kp term itself (see the
comment in _tick), so this node sends p_des as the position setpoint and
v_T as the velocity feedforward. Without the feedforward the lag is about
3.2 m behind a 3 m/s target; with it, about zero.

Safety limits (TODO 2) are applied AFTER the guidance law, so they can
override it:
  * altitude floor: the ground position estimate gets worse as the aircraft
    gets lower, and there is little room to recover;
  * speed limit: the detector runs at about 10 Hz, and an aircraft that
    moves too fast loses the target;
  * geofence: if the target leaves the area, the aircraft must not follow.
"""
import math

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy

from geometry_msgs.msg import PoseStamped
from mavros_msgs.msg import PositionTarget
from nav_msgs.msg import Odometry
from std_msgs.msg import Bool

# MAVROS publishes the pose as BEST_EFFORT, so we must subscribe that way.
SENSOR_QOS = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT,
                        history=HistoryPolicy.KEEP_LAST)

# type_mask: use position AND velocity (and yaw). PX4 tracks the position
# and adds the velocity as a feedforward term. Acceleration and yaw rate are
# ignored.
POS_PLUS_VEL = (PositionTarget.IGNORE_AFX | PositionTarget.IGNORE_AFY |
                PositionTarget.IGNORE_AFZ | PositionTarget.IGNORE_YAW_RATE)


class FollowGuidance(Node):
    def __init__(self):
        super().__init__("follow_guidance")

        self.declare_parameter("standoff", 18.0)        # d, m behind the target
        # Why 12 m up and 18 m back: that is a 34 deg look-down angle at
        # 21.6 m slant range. The angle is chosen for the detector. Measured
        # detector confidence on this target, at 960 px input:
        #
        #   look-down   20    30    35    40    45    50    60
        #   confidence  0.61  0.57  0.65  0.61  0.62  none  none
        #
        # (tools/lookangle_rig, pickup broadside on the desert road.) The
        # detector's training set (COCO) has very few vehicles seen from
        # above, so at 50 deg it stops finding the truck (it reports a cell
        # phone instead). 34 deg is in the flat part of the curve, with
        # margin for the approach.
        # The cost is accuracy: the along-range error grows by 1/sin(theta),
        # which is 1.80 at 34 deg against 1.41 at 45 deg. A less accurate fix
        # is better than no fix, so this is the right choice.
        self.declare_parameter("altitude", 12.0)        # h, m above the target
        self.declare_parameter("feedforward", True)     # set False to see the lag
        self.declare_parameter("max_speed", 8.0)        # m/s, limited by the detector
        self.declare_parameter("altitude_floor", 5.0)   # m, never command lower
        self.declare_parameter("geofence_radius", 100.0)  # m from the map origin
        self.declare_parameter("track_timeout", 1.0)    # s, older tracks are ignored
        self.declare_parameter("rate_hz", 20.0)
        self.declare_parameter("min_speed_for_heading", 0.7)   # m/s
        # The target's heading is low-pass filtered with time constant
        # heading_tau. Without it, the reference point swings quickly around
        # the target every time the target turns, and the aircraft chases it.
        # 2 s of smoothing adds a little lag on real turns.
        self.declare_parameter("heading_tau", 2.0)      # s
        # What we send to PX4 is smoothed with time constant smooth_tau. The
        # track jumps a little at every detection (10 Hz), and PX4 follows
        # each jump at once by tilting the aircraft: measured, the aircraft
        # rocked +/-7 deg at 3 m/s and +/-15 deg at 8 m/s, which swings the
        # camera and makes the target wobble in the image.
        self.declare_parameter("smooth_tau", 1.5)       # s
        self.declare_parameter("start_enabled", True)   # the capstone starts it disabled

        g = lambda n: self.get_parameter(n).value    # short name for reading a parameter
        self.d = float(g("standoff"))
        self.h = float(g("altitude"))
        self.use_ff = bool(g("feedforward"))
        self.vmax = float(g("max_speed"))
        self.floor = float(g("altitude_floor"))
        self.fence = float(g("geofence_radius"))
        self.track_timeout = float(g("track_timeout"))
        self.min_speed = float(g("min_speed_for_heading"))
        self.heading_tau = float(g("heading_tau"))
        self.smooth_tau = float(g("smooth_tau"))
        self.enabled = bool(g("start_enabled"))

        self.track = None          # (t, x, y, vx, vy) of the target, in map
        self.pose = None           # aircraft position (ENU, m)
        self.heading = None        # last valid unit heading of the target (kept when it stops)
        self.cmd = None            # smoothed (px, py, vx, vy, tx, ty): reference, velocity, target

        self.sp = self.create_publisher(PositionTarget, "/mavros/setpoint_raw/local", 10)
        self.pub_des = self.create_publisher(PoseStamped, "/guidance/reference", 1)
        self.create_subscription(Odometry, "/target/track", self._on_track, 10)
        self.create_subscription(PoseStamped, "/mavros/local_position/pose",
                                 self._on_pose, SENSOR_QOS)
        self.create_subscription(Bool, "/guidance/enable", self._on_enable, 10)
        self.dt = 1.0 / float(g("rate_hz"))
        self.create_timer(self.dt, self._tick)

        self.get_logger().info(
            f"standoff {self.d:.1f} m, altitude {self.h:.1f} m, "
            f"feedforward {'on' if self.use_ff else 'OFF'} "
            f"(the proportional term is PX4's MPC_XY_P)")

    def _now(self):
        """Current ROS time in seconds (sim time in simulation)."""
        return self.get_clock().now().nanoseconds * 1e-9

    def _on_track(self, msg):
        p, v = msg.pose.pose.position, msg.twist.twist.linear
        self.track = (self._now(), p.x, p.y, v.x, v.y)

    def _on_pose(self, msg):
        self.pose = msg.pose.position

    def _on_enable(self, msg):
        # The mission manager turns guidance on and off with /guidance/enable.
        if msg.data != self.enabled:
            self.get_logger().info(f"guidance {'enabled' if msg.data else 'disabled'}")
        self.enabled = msg.data

    def _tick(self):
        if not self.enabled or self.pose is None or self.track is None:
            self.cmd = None
            return
        t, tx, ty, tvx, tvy = self.track
        if self._now() - t > self.track_timeout:
            self.cmd = None
            return              # old track: publish nothing rather than guess

        # --- the reference point ------------------------------------------
        # ------------------------------------------------------------------
        # TODO 1: Compute the standoff reference point
        #   - The target is at (tx, ty) and moves at (tvx, tvy). Use self.d
        #     (standoff) and self.h (altitude). Produce px, py, pz.
        #   - Formula: p_des = p_T - d * v_hat_T + h * z_hat, where v_hat_T is
        #     the target's unit heading (velocity divided by speed).
        #   - Only compute a new heading when the speed is above
        #     self.min_speed. Below that the heading is not defined (you would
        #     divide by almost zero). Keep the last valid heading in
        #     self.heading and use it while the target is slow or stopped.
        #   - Optional: smooth the heading with time constant self.heading_tau.
        #   - If there has never been a heading (self.heading is None), stay on
        #     the line from the target to the aircraft, at distance d. Do NOT
        #     fly directly overhead: the look angle is lost, and the detector
        #     does not recognise vehicles seen from straight above.
        # ======================= ADD YOUR CODE BELOW =======================
        speed = math.hypot(tvx, tvy)
        if speed > self.min_speed:
            hx, hy = tvx / speed, tvy / speed      # unit heading of the target
            if self.heading is None:
                self.heading = (hx, hy)
            else:
                # Smooth the heading: each tick, move it a fraction dt / tau
                # of the way toward the new one, then rescale to length 1.
                a = min(1.0, self.dt / self.heading_tau)
                bx = self.heading[0] + a * (hx - self.heading[0])
                by = self.heading[1] + a * (hy - self.heading[1])
                n = math.hypot(bx, by)
                if n > 1e-6:
                    self.heading = (bx / n, by / n)
        # If the target is slow or stopped, the code above leaves
        # self.heading unchanged, so the last valid heading is used.
        if self.heading is None:
            # No heading yet: stay on the current bearing from the target to
            # the aircraft, at distance d.
            #
            # Hovering directly overhead was tried and failed. The camera then
            # looks straight down, the detector stopped seeing the truck, and
            # the mission went to LOST while hovering right above it.
            bx, by = self.pose.x - tx, self.pose.y - ty
            n = math.hypot(bx, by)
            if n > 0.5:
                px, py = tx + self.d * bx / n, ty + self.d * by / n
            else:
                px, py = tx + self.d, ty       # too close to tell a bearing: use East
        else:
            # Stand d metres behind the target, along its heading.
            px = tx - self.d * self.heading[0]
            py = ty - self.d * self.heading[1]
        pz = self.h
        # ======================= END OF YOUR CODE ==========================

        # Velocity: only the target's velocity, as a feedforward.
        #
        # The Kp * (p_des - p_drone) term of the law is computed by PX4 from
        # the position setpoint we send, with its own gain MPC_XY_P (0.95 by
        # default). Do not add our own Kp term here as well: the total gain
        # roughly doubles and the aircraft overshoots. Measured: it flew 5 m
        # past a stationary target, the target ended up behind the camera,
        # and it was lost.
        #
        # With feedforward off, the steady lag is v_T / MPC_XY_P: about 3.2 m
        # behind a 3 m/s target. With it on, the lag is about zero.
        # Read the gain with: ros2 param get /mavros/param MPC_XY_P
        vx = tvx if self.use_ff else 0.0
        vy = tvy if self.use_ff else 0.0
        vz = 0.0

        # Smooth the command: the same "move a fraction dt / tau of the way"
        # as the heading above. The reference point and the target position
        # are also moved forward at the target's smoothed velocity every
        # tick, so they keep up with a moving target instead of lagging tau
        # seconds behind it.
        if self.cmd is None:
            self.cmd = [px, py, vx, vy, tx, ty]
        else:
            a = min(1.0, self.dt / self.smooth_tau)
            cx, cy, cvx, cvy, ctx, cty = self.cmd
            cvx += a * (vx - cvx)
            cvy += a * (vy - cvy)
            mx, my = tvx * self.dt, tvy * self.dt      # how far the target moves per tick
            cx += mx + a * (px - cx - mx)
            cy += my + a * (py - cy - my)
            ctx += mx + a * (tx - ctx - mx)
            cty += my + a * (ty - cty - my)
            self.cmd = [cx, cy, cvx, cvy, ctx, cty]
        px, py, vx, vy, tx_s, ty_s = self.cmd

        # --- the safety limits, applied after the law so they always win ---
        # ------------------------------------------------------------------
        # TODO 2: Apply the safety limits
        #   - Speed: if the horizontal speed hypot(vx, vy) is above self.vmax,
        #     scale vx and vy by the SAME factor. Limiting each one on its own
        #     would also change the direction of travel.
        #   - Altitude floor: pz must not be below self.floor.
        #   - Geofence: if the reference (px, py) is farther than self.fence
        #     from the map origin, scale it back onto the circle of radius
        #     self.fence.
        #   - Keep this block after the guidance law, so the limits always win.
        # ======================= ADD YOUR CODE BELOW =======================
        sp_h = math.hypot(vx, vy)
        if sp_h > self.vmax:
            vx, vy = vx * self.vmax / sp_h, vy * self.vmax / sp_h
        pz = max(pz, self.floor)
        r = math.hypot(px, py)
        if r > self.fence:
            px, py = px * self.fence / r, py * self.fence / r
        # ======================= END OF YOUR CODE ==========================

        # Point the nose at the (smoothed) target. This keeps the target near
        # the middle of the gimbal's yaw range. The gimbal does the fast
        # pointing; if the nose also chased every jump of the track, both
        # would correct the same error at once and the camera overshoots.
        yaw = math.atan2(ty_s - self.pose.y, tx_s - self.pose.x)

        m = PositionTarget()
        m.header.stamp = self.get_clock().now().to_msg()
        m.coordinate_frame = PositionTarget.FRAME_LOCAL_NED   # MAVROS converts: values are ENU
        m.type_mask = POS_PLUS_VEL
        m.position.x, m.position.y, m.position.z = px, py, pz
        m.velocity.x, m.velocity.y, m.velocity.z = vx, vy, vz
        m.yaw = yaw
        self.sp.publish(m)

        # Also publish the reference point, for RViz.
        ref = PoseStamped()
        ref.header = m.header
        ref.header.frame_id = "map"
        ref.pose.position.x, ref.pose.position.y, ref.pose.position.z = px, py, pz
        # Yaw-only quaternion: z = sin(yaw / 2), w = cos(yaw / 2).
        ref.pose.orientation.z = math.sin(yaw / 2.0)
        ref.pose.orientation.w = math.cos(yaw / 2.0)
        self.pub_des.publish(ref)


def main():
    rclpy.init()
    node = FollowGuidance()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()


if __name__ == "__main__":
    main()

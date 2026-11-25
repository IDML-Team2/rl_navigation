"""RL controller: drives along Nav2's path with the trained policy.

Started by navigation.launch.py with controller:=rl. Nav2 keeps doing
everything else: map, AMCL, global planner, behavior tree, recoveries and
deciding when the goal is reached. Only the velocity commands come from here.

    subscribes:  /scan          lidar (frame 'laser', turned into base_link with TF)
                 plan           Nav2's global path (map frame)
                 cmd_vel_rpp    output of Nav2's own controller – only used as a
                                signal "Nav2 is following a path right now"
    TF:          map -> base_link (AMCL)
    publishes:   cmd_vel_nav    -> velocity_smoother -> <namespace>/cmd_vel

Per cycle (10 Hz, like the simulator):
    1. local goal = point on the path lookahead_dist ahead of the robot
    2. observation (core.build_obs) -> policy -> (v, w)
    3. last few cm: stop and turn to the goal heading (Nav2 also checks the yaw)
    4. safety (core.apply_safety, same rule as in training): no forward motion if a
       lidar reading within +-45 degrees in front is closer than stop_dist (core.SAFE_DIST, 0.28 m)
"""

import math

import numpy as np
import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Path
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer, TransformException, TransformListener

from imdl_rl_nav import core


def yaw_of(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class RLController(Node):

    def __init__(self):
        super().__init__('rl_controller')
        p = self.declare_parameter
        policy_file = p('policy_file', '').value
        self.policy = core.NumpyPolicy(policy_file)
        self.lookahead = p('lookahead_dist', 0.6).value
        self.final_tolerance = p('final_tolerance', 0.08).value    # < Nav2 xy_goal_tolerance
        self.stop_dist = p('stop_dist', core.SAFE_DIST).value      # trained with this value
        self.min_range = p('min_range', 0.12).value                # robot.yaml ignore_closer_than_cm
        self.gate_timeout = p('gate_timeout', 0.3).value
        self.dt = 1.0 / p('rate', 10.0).value

        self.scan = self.plan = None
        self.last_gate = None
        self.v = self.w = 0.0
        self.active = False
        self.laser_tf = None
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self.pub = self.create_publisher(Twist, 'cmd_vel_nav', 10)
        self.create_subscription(LaserScan, '/scan', self.on_scan, qos_profile_sensor_data)
        self.create_subscription(Path, 'plan', self.on_plan, 10)
        self.create_subscription(Twist, 'cmd_vel_rpp', self.on_gate, 10)
        self.create_timer(self.dt, self.step)
        self.get_logger().info(f'Policy loaded: {policy_file}')

    # -- inputs ---------------------------------------------------------------
    def on_scan(self, msg):
        self.scan = msg

    def on_plan(self, msg):
        self.plan = np.array([[ps.pose.position.x, ps.pose.position.y] for ps in msg.poses])
        self.goal_yaw = yaw_of(msg.poses[-1].pose.orientation) if msg.poses else 0.0

    def on_gate(self, _msg):
        self.last_gate = self.get_clock().now()

    def robot_pose(self):
        t = self.tf_buffer.lookup_transform('map', 'base_link', Time()).transform
        return t.translation.x, t.translation.y, yaw_of(t.rotation)

    def scan_bins(self):
        """Lidar readings -> robot frame (lidar may be shifted / turned) -> core sectors."""
        if self.laser_tf is None:
            t = self.tf_buffer.lookup_transform('base_link', self.scan.header.frame_id, Time())
            self.laser_tf = (t.transform.translation.x, t.transform.translation.y,
                             yaw_of(t.transform.rotation))
        lx, ly, lyaw = self.laser_tf
        s = self.scan
        r = np.array(s.ranges, dtype=float)
        a = s.angle_min + np.arange(len(r)) * s.angle_increment + lyaw
        r[~np.isfinite(r) | (r < max(s.range_min, self.min_range)) | (r > s.range_max)] = np.inf
        x, y = lx + r * np.cos(a), ly + r * np.sin(a)
        with np.errstate(invalid='ignore'):
            return core.scan_to_bins(np.hypot(x, y), np.arctan2(y, x))

    def local_goal(self, x, y):
        """First path point lookahead_dist away, searched from the point closest to the robot."""
        d = np.hypot(self.plan[:, 0] - x, self.plan[:, 1] - y)
        i = int(np.argmin(d))
        ahead = np.nonzero(d[i:] >= self.lookahead)[0]
        return self.plan[i + ahead[0]] if len(ahead) else self.plan[-1]

    # -- control loop -----------------------------------------------------------
    def publish(self, v, w):
        msg = Twist()
        msg.linear.x, msg.angular.z = float(v), float(w)
        self.pub.publish(msg)

    def step(self):
        now = self.get_clock().now()
        following = self.last_gate is not None and \
            now - self.last_gate < Duration(seconds=self.gate_timeout)
        if not following:
            if self.active:                      # Nav2 finished / recovery: stop once, then be quiet
                self.publish(0.0, 0.0)
                self.v = self.w = 0.0
                self.active = False
            return
        self.active = True
        if self.scan is None or self.plan is None or len(self.plan) == 0:
            self.publish(0.0, 0.0)
            return
        try:
            x, y, yaw = self.robot_pose()
            bins = self.scan_bins()
        except TransformException as e:
            self.get_logger().warn(f'TF not available: {e}', throttle_duration_sec=2.0)
            self.publish(0.0, 0.0)
            return

        gx, gy = self.plan[-1]
        if math.hypot(gx - x, gy - y) < self.final_tolerance:
            err = math.atan2(math.sin(self.goal_yaw - yaw), math.cos(self.goal_yaw - yaw))
            w = math.copysign(min(max(abs(1.5 * err), 0.2), core.W_MAX), err)
            v_cmd, w_cmd = 0.0, w
        else:
            lx, ly = self.local_goal(x, y)
            dist, angle = core.goal_in_robot_frame(x, y, yaw, lx, ly)
            obs = core.build_obs(bins, dist, angle, self.v, self.w)
            v_cmd, w_cmd = core.action_to_cmd(self.policy(obs))
        self.v, self.w = core.limit_accel(v_cmd, w_cmd, self.v, self.w, self.dt)

        self.v, blocked = core.apply_safety(self.v, bins, self.stop_dist)
        if blocked:
            self.get_logger().warn(
                f'Obstacle {core.front_min(bins):.2f} m ahead: turning only',
                throttle_duration_sec=1.0)
        self.publish(self.v, self.w)


def main():
    rclpy.init()
    node = RLController()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.publish(0.0, 0.0)
        node.destroy_node()
        rclpy.try_shutdown()

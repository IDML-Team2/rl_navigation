"""RL controller: drives along Nav2's path with the trained policy.

Started by navigation.launch.py with controller:=rl. Nav2 keeps doing
everything else: map, AMCL, global planner, behavior tree, recoveries and
deciding when the goal is reached. Only the velocity commands come from here.

    subscribes:  /scan          lidar (frame 'laser', turned into base_link with TF)
                 /camera_scan   RealSense, squeezed into a LaserScan by pointcloud_to_laserscan
                                on the Jetson (frame base_link, heights 2-40 cm; robot.launch.py)
                 /cube_scan     cubes from the cube detector (perception-and-navigation), same way
                 plan           Nav2's global path (map frame)
                 cmd_vel_rpp    output of Nav2's own controller – only used as a
                                signal "Nav2 is following a path right now"
    TF:          map -> base_link (AMCL), odom -> base_link (camera memory)
    publishes:   cmd_vel_nav    -> velocity_smoother -> <namespace>/cmd_vel

Per cycle (10 Hz, like the simulator):
    1. local goal = point on the path lookahead_dist ahead of the robot
    2. sectors = closest of lidar and camera memory (core.CameraMemory, as in training)
       observation (core.build_obs) -> policy -> (v, w)
    3. last few cm: stop and turn to the goal heading (Nav2 also checks the yaw)
    4. safety (core.apply_safety, same rule as in training): no forward motion if a
       reading within +-45 degrees in front is closer than stop_dist (core.SAFE_DIST, 0.28 m),
       or straight ahead closer than tip_stop_dist (core.TIP_SAFE_DIST: the camera sticks out)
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
        if self.policy.warning:
            self.get_logger().warn(self.policy.warning)
        self.lookahead = p('lookahead_dist', 0.6).value
        self.final_tolerance = p('final_tolerance', 0.08).value    # < Nav2 xy_goal_tolerance
        self.stop_dist = p('stop_dist', core.SAFE_DIST).value      # trained with this value
        self.tip_stop_dist = p('tip_stop_dist', core.TIP_SAFE_DIST).value
        self.use_camera = p('use_camera', core.USE_CAMERA).value
        camera_topic = p('camera_topic', '/camera_scan').value
        cube_topic = p('cube_topic', '/cube_scan').value              # '' = no cube detector
        self.camera_frame = p('camera_frame', 'camera_link').value  # only to check the position
        self.camera_timeout = p('camera_timeout', 0.5).value
        self.min_range = p('min_range', 0.12).value                # robot.yaml ignore_closer_than_cm
        self.gate_timeout = p('gate_timeout', 0.3).value
        self.dt = 1.0 / p('rate', 10.0).value

        self.scan = self.plan = None
        self.camera = {}                    # topic -> (newest message, time received)
        self.camera_used = {}               # topic -> last message put into its memory
        self.camera_checked = False
        self.memories = {camera_topic: core.CameraMemory()}          # topic -> memory
        if cube_topic:
            self.memories[cube_topic] = core.CameraMemory(max_range=core.CUBE_MAX_RANGE)
        self.last_gate = None
        self.v = self.w = 0.0
        self.active = False
        self.sensor_tf = {}                 # frame -> (x, y, yaw) in base_link, sensors are fixed
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self.pub = self.create_publisher(Twist, 'cmd_vel_nav', 10)
        self.create_subscription(LaserScan, '/scan', self.on_scan, qos_profile_sensor_data)
        if self.use_camera:
            for topic in self.memories:
                self.create_subscription(LaserScan, topic, lambda msg, t=topic: self.on_camera(t, msg),
                                         qos_profile_sensor_data)
        self.create_subscription(Path, 'plan', self.on_plan, 10)
        self.create_subscription(Twist, 'cmd_vel_rpp', self.on_gate, 10)
        self.create_timer(self.dt, self.step)
        self.get_logger().info(f'Policy loaded: {policy_file}')
        self.get_logger().info(f'Camera: {", ".join(self.memories)}' if self.use_camera
                               else 'Camera: off (lidar only)')

    # -- inputs ---------------------------------------------------------------
    def on_scan(self, msg):
        self.scan = msg

    def on_camera(self, topic, msg):
        self.camera[topic] = (msg, self.get_clock().now())

    def on_plan(self, msg):
        self.plan = np.array([[ps.pose.position.x, ps.pose.position.y] for ps in msg.poses])
        self.goal_yaw = yaw_of(msg.poses[-1].pose.orientation) if msg.poses else 0.0

    def on_gate(self, _msg):
        self.last_gate = self.get_clock().now()

    def robot_pose(self, frame='map'):
        t = self.tf_buffer.lookup_transform(frame, 'base_link', Time()).transform
        return t.translation.x, t.translation.y, yaw_of(t.rotation)

    def scan_points(self, s, min_range=0.0):
        """LaserScan -> obstacle points (x, y) in base_link; the sensor may be shifted / turned."""
        frame = s.header.frame_id
        if frame not in self.sensor_tf:
            t = self.tf_buffer.lookup_transform('base_link', frame, Time())
            self.sensor_tf[frame] = (t.transform.translation.x, t.transform.translation.y,
                                     yaw_of(t.transform.rotation))
        sx, sy, syaw = self.sensor_tf[frame]
        r = np.array(s.ranges, dtype=float)
        a = s.angle_min + np.arange(len(r)) * s.angle_increment + syaw
        ok = np.isfinite(r) & (r >= max(s.range_min, min_range)) & (r <= s.range_max)
        return sx + r[ok] * np.cos(a[ok]), sy + r[ok] * np.sin(a[ok])

    def scan_bins(self):
        """Lidar readings -> robot frame -> core sectors."""
        return core.points_to_bins(*self.scan_points(self.scan, self.min_range))

    def check_camera_position(self):
        """Once: does the mounted camera (TF from robot.yaml) sit where training assumed?"""
        self.camera_checked = True
        try:
            t = self.tf_buffer.lookup_transform('base_link', self.camera_frame, Time()).transform
        except TransformException:
            self.get_logger().warn(f'No TF base_link -> {self.camera_frame}: camera position not checked')
            return
        dx, dy = t.translation.x - core.CAM_X, t.translation.y - core.CAM_Y
        if math.hypot(dx, dy) > 0.03:
            self.get_logger().warn(
                f'Camera is at x={t.translation.x:.3f}, y={t.translation.y:.3f} m (robot.yaml), '
                f'but the policy was trained with x={core.CAM_X}, y={core.CAM_Y} (core.py). '
                f'Make them equal and retrain.')

    def camera_bins(self):
        """Feed the newest camera / cube frames into their memories and return the
        remembered sectors. Each memory is only cleared by its own source: the full scan
        looks over a 3 cm cube and must not erase it."""
        now = self.get_clock().now()
        pose, t = self.robot_pose('odom'), now.nanoseconds * 1e-9
        any_fresh = False
        for topic, memory in self.memories.items():
            msg, received = self.camera.get(topic, (None, None))
            points = None
            if msg is not None and now - received <= Duration(seconds=self.camera_timeout):
                any_fresh = True
                if msg is not self.camera_used.get(topic):
                    self.camera_used[topic] = msg
                    x, y = self.scan_points(msg)
                    near = np.hypot(x - core.CAM_X, y - core.CAM_Y) <= memory.max_range  # as in training
                    points = np.column_stack([x[near], y[near]])
            memory.update(pose, t, points)
        if not any_fresh:
            self.get_logger().warn(f'No camera data ({", ".join(self.memories)}): '
                                   f'only the lidar sees obstacles', throttle_duration_sec=5.0)
        return np.minimum.reduce([m.bins(pose) for m in self.memories.values()])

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
            if self.use_camera:
                if not self.camera_checked:
                    self.check_camera_position()
                bins = np.minimum(bins, self.camera_bins())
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

        self.v, blocked = core.apply_safety(self.v, bins, self.stop_dist, self.tip_stop_dist)
        if blocked:
            self.get_logger().warn(
                f'Obstacle {core.front_min(bins):.2f} m ahead '
                f'({core.tip_min(bins):.2f} m straight ahead): turning only',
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

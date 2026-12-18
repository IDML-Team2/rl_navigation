"""Control the robot from the browser: click a point in the enclosure and drive there,
or let it find a cube of one colour and stop straight in front of it (cube_hunt.py).

    ros2 run imdl_nav gui                # then open http://127.0.0.1:8080
    ros2 run imdl_nav gui --port 8090

Requires gehege_start (Nav2) running. The page is served to this PC only.
Finding cubes requires the cube detector (perception-and-navigation, started by
robot.launch.py on the Jetson): it publishes /cube_detections.

All ROS work happens in one thread (the executor). The web server threads only read
the prepared JSON and put commands into a queue, which the ROS thread works through.

Closing this program stops a drive that was started here.
"""

import argparse
import base64
import json
import math
import os
import queue
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import numpy as np
import rclpy
import yaml
from action_msgs.msg import GoalStatus
from action_msgs.srv import CancelGoal
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import PoseWithCovarianceStamped, Twist
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import OccupancyGrid, Path
from rclpy.action import ActionClient
from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from rclpy.time import Time
from scipy import ndimage
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformException, TransformListener

from imdl_nav import cube_hunt, marks
from imdl_nav.nav_client import make_pose

# A goal must be this far from walls: Nav2 keeps the robot center 0.195 m (radius + margin)
# away from them; head-on, the 0.28 m safety rule stops it at 0.28 m, within the
# 0.10 m goal tolerance of goals 0.22 m from a wall.
MIN_WALL_CLEARANCE = 0.22
MAX_SCAN_POINTS = 240
LIDAR_MIN_RANGE = 0.12
STOP_TIMEOUT = 3.0
ACTIVE_PHASES = ('sending', 'driving', 'stopping', 'aligning')
LOOK_TIME = 1.5              # s to stand still at a search pose, so the detector can look
ALIGN_TIMEOUT = 10.0         # s
LOST_TIME = 3.0              # s without a detection while aligning -> cube moved, search again


def yaw_of(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def rotate(q, v):
    """Rotate vector v (x, y, z) by quaternion q."""
    x, y, z = v
    qx, qy, qz, qw = q.x, q.y, q.z, q.w
    tx, ty, tz = 2 * (qy * z - qz * y), 2 * (qz * x - qx * z), 2 * (qx * y - qy * x)
    return (x + qw * tx + qy * tz - qz * ty, y + qw * ty + qz * tx - qx * tz,
            z + qw * tz + qx * ty - qy * tx)


class GuiNode(Node):

    def __init__(self):
        super().__init__('gehege_gui')
        share = get_package_share_directory('imdl_nav')
        with open(os.path.join(share, 'config', 'robot.yaml')) as f:
            robot = yaml.safe_load(f)
        self.robot_radius = (robot['robot']['radius_cm'] + robot['robot']['safety_margin_cm']) / 100.0
        self.search_plan = []                # filled by page_config: where to look for cubes
        self.config_json = json.dumps(self.page_config()).encode()

        self.lock = threading.Lock()         # protects what the web server threads read
        self.commands = queue.SimpleQueue()
        self.state_json = b'{}'
        self.map_json = b'{}'
        self.map_version = 0
        self.grid = None
        self.scan_points = np.zeros((0, 2))

        self.scan = None
        self.scan_time = 0.0
        self.plan = []
        self.pose_sigma = None
        self.velocity = (0.0, 0.0, 0.0)      # v, w, time
        self.nav_active = None
        self.node_names = []

        self.phase = 'idle'
        self.message = 'Ready.'
        self.goal = None
        self.remaining = None
        self.generation = 0
        self.stop_requested = False
        self.stop_time = 0.0
        self.zero_ticks = 0
        self.cubes = cube_hunt.CubeTracker()
        self.cube_time = 0.0                 # last message of the cube detector
        self.hunt = None                     # running cube search, see start_hunt

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.client = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        self.cancel_all = self.create_client(CancelGoal, 'navigate_to_pose/_action/cancel_goal')
        self.is_active = self.create_client(Trigger, 'lifecycle_manager_navigation/is_active')
        self.stop_pub = self.create_publisher(Twist, 'cmd_vel_nav', 10)

        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(OccupancyGrid, '/map', self.on_map, latched)
        self.create_subscription(LaserScan, '/scan', self.on_scan, qos_profile_sensor_data)
        self.create_subscription(Path, 'plan', self.on_plan, 10)
        self.create_subscription(PoseWithCovarianceStamped, '/amcl_pose', self.on_amcl, latched)
        namespace = '/' + str(robot['namespace']).strip('/')
        self.create_subscription(Twist, namespace + '/cmd_vel', self.on_velocity, 10)
        self.create_subscription(String, '/cube_detections', self.on_cubes, 10)

        self.create_timer(0.05, self.work_commands)
        self.create_timer(0.2, self.publish_state)
        self.create_timer(1.0, self.check_health)

    def page_config(self):
        """Marks and geometry for the page. Works without marks (plain map)."""
        angle, points, enclosure, center = 0.0, [], None, None
        try:
            config = marks.load()
            angle = float(config['enclosure']['angle_deg'])
            e = config['enclosure']
            if 'size_x' in e:              # straight outline of the walls, measured from the map
                enclosure = {k: float(e[k]) for k in ('center_x', 'center_y', 'size_x', 'size_y', 'angle_deg')}
            for name in config['marks']:
                x, y = marks.to_map(float(config['marks'][name]['x']),
                                    float(config['marks'][name]['y']), config)
                gx, gy, yaw = marks.goal_pose(name, config)
                points.append({'name': name, 'x': x, 'y': y,
                               'goal': {'x': gx, 'y': gy, 'yaw': math.radians(yaw)}})
            center = marks.to_map(0.0, 0.0, config)
        except (OSError, ValueError, KeyError) as error:
            self.get_logger().warn(f'No floor marks available: {error}')
        corners = [(p['goal']['x'], p['goal']['y'], p['goal']['yaw']) for p in points if p['name'] != 'M']
        self.search_plan = cube_hunt.search_poses(center, corners, math.radians(angle))
        return {'marks': points, 'view_angle_deg': angle, 'enclosure': enclosure, 'robot_radius': self.robot_radius,
                'min_wall_clearance': MIN_WALL_CLEARANCE, 'colors': list(cube_hunt.COLORS),
                'cube_stop_dist': cube_hunt.CUBE_STOP_DIST}

    # -- inputs -------------------------------------------------------------------
    def on_map(self, msg):
        h, w = msg.info.height, msg.info.width
        data = np.array(msg.data, dtype=np.int16).reshape(h, w)
        cells = np.ones((h, w), dtype=np.uint8)          # 0 free, 1 unknown, 2 occupied
        cells[(data >= 0) & (data < 50)] = 0
        cells[data >= 50] = 2
        resolution = float(msg.info.resolution)
        clearance = ndimage.distance_transform_edt(cells == 0) * resolution
        nogo = (cells == 0) & (clearance < MIN_WALL_CLEARANCE)
        origin = (float(msg.info.origin.position.x), float(msg.info.origin.position.y))
        payload = json.dumps({
            'width': w, 'height': h, 'resolution': resolution, 'origin': origin,
            'cells': base64.b64encode(cells.tobytes()).decode(),
            'nogo': base64.b64encode(nogo.astype(np.uint8).tobytes()).decode(),
        }).encode()
        with self.lock:
            self.grid = {'cells': cells, 'clearance': clearance, 'resolution': resolution,
                         'origin': origin, 'width': w, 'height': h}
            self.map_json = payload
            self.map_version += 1

    def on_scan(self, msg):
        self.scan = msg
        self.scan_time = time.monotonic()

    def on_plan(self, msg):
        self.plan = [[round(p.pose.position.x, 3), round(p.pose.position.y, 3)] for p in msg.poses]

    def on_amcl(self, msg):
        self.pose_sigma = math.sqrt(max(msg.pose.covariance[0] + msg.pose.covariance[7], 0.0))

    def on_velocity(self, msg):
        self.velocity = (msg.linear.x, msg.angular.z, time.monotonic())

    def on_cubes(self, msg):
        """Cube detector: JSON {frame_id, detections: [{color, xyz_m}]} in the camera frame
        -> map coordinates -> CubeTracker (only detections the team measured as reliable)."""
        self.cube_time = time.monotonic()
        try:
            data = json.loads(msg.data)
            t = self.tf_buffer.lookup_transform('map', data['frame_id'], Time()).transform
        except (ValueError, KeyError, TransformException):
            return
        v, w, stamp = self.velocity
        turn = w if time.monotonic() - stamp < 0.5 else 0.0
        for d in data.get('detections', []):
            try:
                color, xyz = str(d['color']), [float(c) for c in d['xyz_m']]
            except (KeyError, TypeError, ValueError):
                continue
            px, py, pz = rotate(t.rotation, xyz)
            x, y, z = t.translation.x + px, t.translation.y + py, t.translation.z + pz
            if self.cubes.usable(math.sqrt(sum(c * c for c in xyz)), z, turn):
                self.cubes.add(color, x, y)

    def check_health(self):
        self.node_names = [name for name, _ns in self.get_node_names_and_namespaces()]
        if not self.is_active.service_is_ready():
            self.nav_active = None
            return
        future = self.is_active.call_async(Trigger.Request())
        future.add_done_callback(self.on_nav_active)

    def on_nav_active(self, future):
        try:
            self.nav_active = bool(future.result().success)
        except Exception:                                # service went away while asking
            self.nav_active = None

    # -- goals --------------------------------------------------------------------
    def goal_problem(self, x, y):
        """Why this point cannot be a goal (German text for the page), or None."""
        with self.lock:
            grid, points = self.grid, self.scan_points
        if grid is None:
            return 'The map is not loaded yet.'
        col = math.floor((x - grid['origin'][0]) / grid['resolution'])
        row = math.floor((y - grid['origin'][1]) / grid['resolution'])
        if not (0 <= row < grid['height'] and 0 <= col < grid['width']) or grid['cells'][row, col] != 0:
            return 'This point is outside the enclosure.'
        if grid['clearance'][row, col] < MIN_WALL_CLEARANCE:
            return 'Too close to the wall.'
        if len(points) and np.hypot(points[:, 0] - x, points[:, 1] - y).min() < self.robot_radius:
            return 'There is an obstacle at this point.'
        return None

    def block_reason(self):
        """Why no drive can be started right now, or None."""
        if 'slam_toolbox' in self.node_names:
            return 'SLAM is still running on the Jetson. Stop mapping.launch.py and start robot.launch.py.'
        if self.nav_active is None:
            return 'Nav2 is not running. Start gehege_start first.'
        if not self.nav_active:
            return 'Nav2 is still starting. Wait for "Managed nodes are active".'
        if time.monotonic() - self.scan_time > 2.0:
            return 'No lidar data. Is robot.launch.py running on the Jetson?'
        return None

    def work_commands(self):
        while not self.commands.empty():
            command = self.commands.get()
            if command[0] == 'goal':
                self.hunt = None
                self.send_goal(*command[1:])
            elif command[0] == 'hunt':
                self.start_hunt(command[1])
            elif command[0] == 'forget':
                self.cubes.forget()
            else:
                self.stop()
        self.hunt_tick()
        if self.zero_ticks > 0:
            self.zero_ticks -= 1
            self.stop_pub.publish(Twist())
        if self.phase == 'stopping' and time.monotonic() - self.stop_time > STOP_TIMEOUT:
            self.phase, self.message = 'stopped', 'Stopped.'

    def send_goal(self, x, y, yaw, label):
        self.generation += 1
        generation = self.generation
        self.stop_requested = False
        self.phase, self.message = 'sending', f'Sending goal {label} …'
        self.goal = {'x': x, 'y': y, 'yaw': yaw, 'label': label}
        self.remaining = None
        goal = NavigateToPose.Goal()
        goal.pose = make_pose(x, y, math.degrees(yaw), self.get_clock().now().to_msg())
        future = self.client.send_goal_async(
            goal, feedback_callback=lambda msg: self.on_feedback(generation, msg))
        future.add_done_callback(lambda f: self.on_accepted(generation, f))

    def on_feedback(self, generation, msg):
        if generation == self.generation:
            self.remaining = float(msg.feedback.distance_remaining)

    def on_accepted(self, generation, future):
        if generation != self.generation:
            return
        handle = future.result()
        if not handle.accepted:
            self.phase, self.message = 'failed', 'Nav2 rejected the goal.'
            self.goal = None
            return
        if self.stop_requested:
            handle.cancel_goal_async()
        else:
            self.phase, self.message = 'driving', f"Driving to {self.goal['label']}."
        handle.get_result_async().add_done_callback(lambda f: self.on_result(generation, f))

    def on_result(self, generation, future):
        if generation != self.generation:
            return                                       # replaced by a newer goal
        status = future.result().status
        if status == GoalStatus.STATUS_SUCCEEDED:
            self.phase, self.message = 'reached', f"Reached {self.goal['label']}."
        elif status == GoalStatus.STATUS_CANCELED:
            self.phase, self.message = 'stopped', 'Stopped.'
        else:
            self.phase = 'failed'
            self.message = 'Goal not reached: the way is blocked or there is no path.'
        self.goal = None
        self.remaining = None
        if self.hunt:
            self.hunt_result(status)

    def stop(self):
        """Cancel every Nav2 goal (also from fahre / go_to) and command zero velocity."""
        self.zero_ticks = 10
        self.stop_requested = True
        self.hunt = None
        if self.cancel_all.service_is_ready():
            self.cancel_all.call_async(CancelGoal.Request())     # empty request = all goals
        if self.phase in ('sending', 'driving'):
            self.phase, self.message = 'stopping', 'Stopping …'
            self.stop_time = time.monotonic()
        elif self.phase == 'aligning':
            self.phase, self.message = 'stopped', 'Stopped.'
        elif self.phase != 'stopping':
            self.phase, self.message = 'stopped', 'Stopped.'

    # -- cubes: find one colour and stop straight in front of it ---------------------
    def start_hunt(self, color):
        self.hunt = {'color': color, 'stage': 'start', 'plan': list(self.search_plan),
                     'cube': None, 'since': time.monotonic(), 'sent': 0.0}
        self.hunt_next()

    def hunt_fail(self, text):
        self.hunt = None
        self.phase, self.message = 'failed', text
        self.zero_ticks = 5

    def hunt_next(self):
        """Known cube -> drive in front of it; else go to the next search pose."""
        h = self.hunt
        cube = self.cubes.position(h['color'])
        if cube is not None:
            self.hunt_approach(cube)
            return
        while h['plan']:
            x, y, yaw = h['plan'].pop(0)
            if self.goal_problem(x, y) is None:
                h['stage'] = 'search'
                self.send_goal(x, y, yaw, f"search {h['color']}")
                self.message = f"Looking for the {h['color']} cube …"
                return
        self.hunt_fail(f"No {h['color']} cube found. Is the cube detector running on the Jetson?")

    def hunt_approach(self, cube):
        h = self.hunt
        pose = self.robot_pose()
        if pose is None:
            self.hunt_fail('The robot position is not known.')
            return
        target = cube_hunt.approach_pose(cube, (pose['x'], pose['y']), self.goal_problem)
        if target is None:
            self.hunt_fail(f"There is no free spot in front of the {h['color']} cube.")
            return
        h.update(stage='approach', cube=cube, sent=time.monotonic())
        self.send_goal(*target, f"{h['color']} cube")

    def hunt_result(self, status):
        h = self.hunt
        if status == GoalStatus.STATUS_CANCELED:
            self.hunt = None
        elif h['stage'] == 'search':
            # reached or not: look around a moment, then the next pose
            h.update(stage='look', since=time.monotonic())
            self.phase, self.message = 'driving', f"Looking for the {h['color']} cube …"
        elif h['stage'] == 'approach':
            if status == GoalStatus.STATUS_SUCCEEDED:
                h.update(stage='align', since=time.monotonic(), ok=0)
                self.phase, self.message = 'aligning', f"Turning straight towards the {h['color']} cube …"
            else:
                self.hunt_fail(f"Could not drive to the {h['color']} cube.")

    def hunt_tick(self):
        """Every 50 ms: switch from searching to approaching, follow a better cube
        estimate, turn straight at the end."""
        h = self.hunt
        if not h:
            return
        now = time.monotonic()
        cube = self.cubes.position(h['color'])
        if h['stage'] in ('search', 'look') and cube is not None:
            self.hunt_approach(cube)                  # found it: replaces the search goal
        elif h['stage'] == 'look' and now - h['since'] > LOOK_TIME:
            self.hunt_next()
        elif h['stage'] == 'approach' and cube is not None and now - h['sent'] > 2.0 \
                and math.hypot(cube[0] - h['cube'][0], cube[1] - h['cube'][1]) > 0.08:
            self.hunt_approach(cube)                  # closer = better estimate: correct the goal
        elif h['stage'] == 'align':
            self.hunt_align(cube, now)

    def hunt_align(self, cube, now):
        h = self.hunt
        last = self.cubes.seen.get(h['color'], [(0, 0, 0.0)])[-1][2]
        if cube is None or (now - h['since'] > LOST_TIME and now - last > LOST_TIME):
            self.cubes.forget(h['color'])             # not there any more: it was moved
            self.stop_pub.publish(Twist())
            h['plan'] = list(self.search_plan)
            self.message = f"The {h['color']} cube is not there any more. Searching again …"
            self.hunt_next()
            return
        pose = self.robot_pose()
        if pose is None:
            return
        w, error = cube_hunt.align_command((pose['x'], pose['y'], pose['yaw']), cube)
        h['ok'] = h['ok'] + 1 if w == 0.0 else 0
        if h['ok'] >= 4 or now - h['since'] > ALIGN_TIMEOUT:
            self.stop_pub.publish(Twist())
            self.zero_ticks = 5
            dist = math.hypot(cube[0] - pose['x'], cube[1] - pose['y'])
            self.phase = 'reached'
            self.message = (f"In front of the {h['color']} cube: {dist * 100:.0f} cm from the robot center, "
                            f"{math.degrees(abs(error)):.1f}° off straight.")
            self.hunt = None
            return
        cmd = Twist()
        cmd.angular.z = float(w)
        self.stop_pub.publish(cmd)

    # -- state for the page ---------------------------------------------------------
    def robot_pose(self):
        try:
            t = self.tf_buffer.lookup_transform('map', 'base_link', Time()).transform
        except TransformException:
            return None
        return {'x': round(t.translation.x, 3), 'y': round(t.translation.y, 3),
                'yaw': round(yaw_of(t.rotation), 3)}

    def scan_in_map(self):
        s = self.scan
        if s is None or time.monotonic() - self.scan_time > 2.0:
            return np.zeros((0, 2))
        try:
            t = self.tf_buffer.lookup_transform('map', s.header.frame_id, Time()).transform
        except TransformException:
            return np.zeros((0, 2))
        ranges = np.array(s.ranges, dtype=float)
        angles = s.angle_min + np.arange(len(ranges)) * s.angle_increment + yaw_of(t.rotation)
        valid = np.isfinite(ranges) & (ranges >= max(s.range_min, LIDAR_MIN_RANGE)) \
            & (ranges <= s.range_max)
        ranges, angles = ranges[valid], angles[valid]
        step = max(1, math.ceil(len(ranges) / MAX_SCAN_POINTS))
        ranges, angles = ranges[::step], angles[::step]
        return np.column_stack((t.translation.x + ranges * np.cos(angles),
                                t.translation.y + ranges * np.sin(angles)))

    def publish_state(self):
        now = time.monotonic()
        points = self.scan_in_map()
        pose = self.robot_pose()
        v, w, stamp = self.velocity
        if now - stamp > 0.5:
            v, w = 0.0, 0.0
        names = self.node_names
        warnings = []
        duplicates = sorted({n for n in ('odom_to_tf', 'scan_restamper') if names.count(n) > 1})
        if duplicates:
            warnings.append('Old processes are running twice on the Jetson: ' + ', '.join(duplicates)
                            + '. Stop them and restart robot.launch.py.')
        block = self.block_reason()
        if block is None and pose is None:
            block = 'The robot position is not known yet.'
        state = {
            'phase': self.phase, 'message': self.message, 'goal': self.goal,
            'remaining': self.remaining, 'pose': pose, 'plan': self.plan,
            'scan': np.round(points, 3).tolist(),
            'velocity': {'v': round(v, 3), 'w': round(w, 3)},
            'block': block, 'warnings': warnings, 'map_version': self.map_version,
            'cubes': self.cubes.summary(now),
            'hunt': {'color': self.hunt['color'], 'stage': self.hunt['stage']} if self.hunt else None,
            'health': {
                'nav': 'ok' if self.nav_active else 'wait' if self.nav_active is False else 'off',
                'lidar': 'ok' if now - self.scan_time <= 2.0 else 'off',
                'pose': 'off' if pose is None else 'warn' if (self.pose_sigma or 0.0) > 0.2 else 'ok',
                'controller': 'RL-Policy' if 'rl_controller' in names else 'Nav2 RPP',
                'cubes': 'ok' if now - self.cube_time <= 2.0 else 'off',
            },
        }
        with self.lock:
            self.scan_points = points
            self.state_json = json.dumps(state).encode()

    def can_accept_goal(self):
        with self.lock:
            return json.loads(self.state_json or b'{}').get('block')


def make_handler(node, page_path, port):
    # Any port: a forwarded port (VS Code, ssh -L) may differ on the viewing PC.
    allowed_hosts = {'127.0.0.1', 'localhost'}

    class Handler(BaseHTTPRequestHandler):

        def log_message(self, *args):
            pass

        def reply(self, code, body, content_type='application/json'):
            self.send_response(code)
            self.send_header('Content-Type', content_type)
            self.send_header('Content-Length', str(len(body)))
            self.send_header('Cache-Control', 'no-store')
            self.send_header('X-Content-Type-Options', 'nosniff')
            self.end_headers()
            self.wfile.write(body)

        def error(self, code, text):
            self.reply(code, json.dumps({'error': text}).encode())

        def host_ok(self):
            if self.headers.get('Host', '').rsplit(':', 1)[0] in allowed_hosts:
                return True
            self.error(403, 'Only reachable from this PC.')
            return False

        def do_GET(self):
            if not self.host_ok():
                return
            if self.path == '/':
                with open(page_path, 'rb') as f:
                    self.reply(200, f.read(), 'text/html; charset=utf-8')
            elif self.path == '/api/state':
                with node.lock:
                    body = node.state_json
                self.reply(200, body)
            elif self.path == '/api/map':
                with node.lock:
                    body = node.map_json
                self.reply(200, body)
            elif self.path == '/api/config':
                self.reply(200, node.config_json)
            else:
                self.error(404, 'Not found.')

        def do_POST(self):
            # Requiring JSON means other websites cannot trigger a drive from the browser.
            if not self.host_ok():
                return
            if self.headers.get('Content-Type', '').split(';')[0].strip() != 'application/json':
                self.error(415, 'JSON expected.')
                return
            if self.path == '/api/stop':
                node.commands.put(('stop',))
                self.reply(200, b'{"ok":true}')
            elif self.path == '/api/goal':
                self.post_goal()
            elif self.path == '/api/hunt':
                self.post_hunt()
            elif self.path == '/api/forget':
                node.commands.put(('forget',))
                self.reply(200, b'{"ok":true}')
            else:
                self.error(404, 'Not found.')

        def post_goal(self):
            try:
                length = int(self.headers.get('Content-Length', '0'))
                if not 0 < length <= 1024:
                    raise ValueError
                data = json.loads(self.rfile.read(length))
                x, y, yaw = float(data['x']), float(data['y']), float(data['yaw'])
                label = str(data.get('label', 'Point'))[:20]
                if not all(math.isfinite(v) for v in (x, y, yaw)):
                    raise ValueError
            except (ValueError, KeyError, TypeError):
                self.error(400, 'Invalid goal.')
                return
            problem = node.can_accept_goal() or node.goal_problem(x, y)
            if problem:
                self.error(409, problem)
                return
            node.commands.put(('goal', x, y, yaw, label))
            self.reply(200, b'{"ok":true}')

        def post_hunt(self):
            try:
                length = int(self.headers.get('Content-Length', '0'))
                if not 0 < length <= 256:
                    raise ValueError
                color = str(json.loads(self.rfile.read(length))['color'])
                if color not in cube_hunt.COLORS:
                    raise ValueError
            except (ValueError, KeyError, TypeError):
                self.error(400, 'Unknown colour.')
                return
            problem = node.can_accept_goal()
            if problem:
                self.error(409, problem)
                return
            node.commands.put(('hunt', color))
            self.reply(200, b'{"ok":true}')

    return Handler


def main():
    parser = argparse.ArgumentParser(description='Browser control for the enclosure.')
    parser.add_argument('--port', type=int, default=8080)
    args, ros_args = parser.parse_known_args()

    rclpy.init(args=ros_args, signal_handler_options=SignalHandlerOptions.NO)
    node = GuiNode()
    executor = SingleThreadedExecutor()
    executor.add_node(node)

    def spin():
        try:
            executor.spin()
        except ExternalShutdownException:
            pass

    spin_thread = threading.Thread(target=spin, daemon=True)
    spin_thread.start()
    page = os.path.join(get_package_share_directory('imdl_nav'), 'gui', 'index.html')
    try:
        server = ThreadingHTTPServer(('127.0.0.1', args.port), make_handler(node, page, args.port))
    except OSError as error:
        print(f'Port {args.port} is in use ({error}). Try: ros2 run imdl_nav gui --port 8090')
        executor.shutdown()
        spin_thread.join(timeout=2.0)
        node.destroy_node()
        rclpy.try_shutdown()
        raise SystemExit(1)
    server.daemon_threads = True
    print(f'\n  Enclosure control: http://127.0.0.1:{args.port}\n  Stop with Ctrl+C\n', flush=True)
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        server.server_close()
        if node.phase in ACTIVE_PHASES:
            node.commands.put(('stop',))
            time.sleep(0.8)                              # let the ROS thread send the stop
        executor.shutdown()
        spin_thread.join(timeout=2.0)
        node.destroy_node()
        rclpy.try_shutdown()

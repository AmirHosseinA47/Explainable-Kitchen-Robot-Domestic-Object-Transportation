#!/usr/bin/env python3
"""Robot skills for the kitchen scenario, offered as one ROS 2 service for the behaviour tree.

    ros2 run kitchen_gazebo kitchen_skills.py
    ros2 service call /kitchen_skills/execute kitchen_interfaces/srv/Skill \
        "{skill: navigate, params_json: '{\"to\": \"counter\"}'}"

Skills: move_torso, park_arms, look_at, navigate, detect, pick, place, take_out, put_away,
inspect, battery, charge, object_pose, state, make_plan.
Every call returns success, a message that says what happened and why (for the explanation
log), and a JSON result. Each call is also published on /kitchen_skills/events (with its result).
A step inside a skill that had to be repeated (a Nav2 goal sent again after it was refused, a
simulator call repeated after a timeout) is listed in the result's `retries` (success or not).
Failures the behaviour tree reacts to carry a reason code: the message starts with it
("item_gone: breakfast_cereal is not in ...") and the result JSON is {"reason": code, ...}:
  item_gone      take_out: the object is not (or no longer) at its storage pose
  dropped        navigate: the carried object slipped out of the hand on the way (variant V8)
  battery_empty  a skill that drives or handles objects was called with the battery at 0 %

How the parts work:
  - navigate: Nav2 (NavigateToPose). A heading change of more than ~30 deg is done at the aisle
    centre, the only place where the PR2 with parked arms has room to turn (0.81 m radius). A
    sideways drive longer than 1.6 m (along the counters) goes in equal legs, one Nav2 goal each.
  - detect: a simulated head camera (a "logical camera"): an object is seen when its centre is
    inside the camera's field of view (57 x 45 deg, 0.4-3.5 m) of the PR2's head_plate_frame.
    Object poses come from the simulator; occlusion is not modelled.
  - pick / place: the robot does not grasp and its arms stay parked. A few seconds after it has
    seen an object within reach, the object moves from the surface into the left hand, the arm the
    lab's plan uses (just below the parked gripper); at the goal it moves from the hand onto the surface. The
    checks are the ones an arm would need: the object must have been seen and be within reach,
    the goal must be within reach and free. Exception (scene.yaml table_layout, a simulation
    assumption): at the island spots of table_layout the goal need not be within the 0.85 m reach,
    so the robot sets all four seats and the middle from the island's south end; the goal must still
    be in front of it, at a reachable height and free. Moving the object is a pose change in the simulator
    (gz service set_pose); in the hand a fixed joint (Gazebo DetachableJoint) holds it while the
    robot drives. Grasping with the arms is not needed for the project (decided with the
    professor) and was the slowest, least reliable part.
  - take_out / put_away: the objects start put away (milk in the fridge, cereal and bowl in
    drawers). The robot cannot open doors or drawers, so it stands in front of the storage for
    `storage_time` (10 s: opening, taking out, closing), then the object moves into its hand; putting
    away is the reverse. Doors and drawers stay closed in the simulation. take_out also says whether
    a perishable item is past its best-before date (facts: expiry, today) and fails with item_gone
    when the object is not at its storage pose.
  - inspect: drives to a storage place (unless it stands there already), looks into it for `inspect_time`
    (3 s) and lists which of the objects kept there are there (spawned and at their storage pose) and which
    are missing.
  - place: x, y on a surface, or a named spot: the island spots of table_layout (seat_a.main,
    seat_a.side, ..., seat_d.main, seat_d.side, middle[0..4]; no reach limit, see above) and the
    counter spot set_aside.
  - battery / charge: a simulated battery (scene.yaml `battery`), starting at facts: battery. It
    drains per metre driven (odometry) and per object handled (take_out, put_away, pick, place).
    charge drives to the charging station (standing pose `charger`), waits and sets it to 100 %.
  - knowledge (kitchen_knowledge.py): what the robot knows during the run, the static facts of
    scene.yaml and the run state: per object present / missing / expired (unknown until inspect or
    take_out), the battery and the held object and what is on the island. A JSON
    snapshot goes out on /kitchen/knowledge (transient local) after every change.
  - make_plan {people, cereal, switches, declined, assume_present, without, compare_without, purpose,
    log_dir}: the task planner (kitchen_planner.py, PDDL domain config/breakfast.pddl, Fast Downward) from what
    the robot knows now (assume_present: as if every object were there): seats, problems, items left out, each
    item's island spot, the inspection tour of the needed places not inspected yet and the order to serve the
    items in from where it ends, with cost, engine, solving time, the conditions applied and the battery
    needed; compare_without (['perishables_last']): the serving also planned without those conditions, its
    cost in `compared`. {items, drop}: replans the rest of the plan in force without the objects in `drop`
    and the items that depend on them (no glasses without the orange juice). `purpose`
    (what the plan is for, e.g. battery, plan, replan) comes back in the result. The domain, problem and
    plan files of every call are saved into the log folder (log_dir; default: parameter log_dir,
    ~/kitchen_bt_runs, folder plans_<start time>).
  - navigate waits until the odometry says the base has stopped (at most 3 s) before it answers, and
    measures the distance to the standing pose after that.
  - variants (scene.yaml `flags`): remove_after_inspection removes an object from Gazebo once the
    robot moves on after inspecting its storage place; drop_while_carrying releases the object's
    hand joint halfway through the drive that carries it to the island. The object then lands
    beside the robot on the hand's side, off every route its base drives (drive_routes): the robot
    drives sideways towards its left hand on the way to the island, so straight below the hand
    would be in its path.
"""
import json
import math
import os
import re
import subprocess
import threading
import time
from datetime import date

import numpy as np
import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import PoseStamped
from kitchen_interfaces.srv import Skill
from kitchen_knowledge import KitchenKnowledge
import kitchen_planner
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import Odometry
from rclpy.action import ActionClient
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from sensor_msgs.msg import JointState
from std_msgs.msg import Empty, Float64, String
from tf2_msgs.msg import TFMessage
from tf2_ros import Buffer, TransformListener

from make_gazebo_urdfs import CARRIED_OBJECTS, CONTROLLED_JOINTS
from pr2_ik import Chain
from scene_variants import apply_variant

# Object geometry: bounding-box size and centre relative to the model origin. The lab's three come
# from their meshes; the simple-shape models made for the table for two are centred on their origin.
OBJECTS = {
    'milk': {'size': (0.064, 0.065, 0.194), 'center': (0.0, 0.0, 0.009)},
    'breakfast_cereal': {'size': (0.147, 0.058, 0.224), 'center': (-0.001, -0.001, 0.010)},
    'bowl': {'size': (0.140, 0.139, 0.067), 'center': (0.0, -0.002, 0.0015)},
    'cheese': {'size': (0.09, 0.06, 0.03), 'center': (0.0, 0.0, 0.0)},
    'orange_juice': {'size': (0.06, 0.06, 0.20), 'center': (0.0, 0.0, 0.0)},
    'bread': {'size': (0.14, 0.08, 0.07), 'center': (0.0, 0.0, 0.0)},
}
# The bowls, plates and glasses of the table for up to four share their model (scene.yaml object_models).
for _n in range(2, 5):
    OBJECTS[f'bowl_{_n}'] = dict(OBJECTS['bowl'])
for _n in range(1, 5):
    OBJECTS[f'plate_{_n}'] = {'size': (0.16, 0.16, 0.015), 'center': (0.0, 0.0, 0.0)}
    OBJECTS[f'glass_{_n}'] = {'size': (0.065, 0.065, 0.10), 'center': (0.0, 0.0, 0.0)}
SIDE_NAME = {'l': 'left', 'r': 'right'}
ARM_JOINTS = {s: [n for n in CONTROLLED_JOINTS if n.startswith(f'{s}_') and 'gripper' not in n] for s in 'lr'}
GRIPPER_CLOSED = 0.0
# Where the robot can take an object from or put it down: in front of it, at most REACH from the
# robot centre (about the PR2 arm's reach from its shoulders), on a surface 0.5-1.3 m high.
REACH = 0.85
MIN_FRONT = 0.25
SURFACE_HEIGHTS = (0.5, 1.3)
HANDOVER_DELAY = 4.0   # s between seeing / arriving and the object moving (the time an arm would take)
HAND_GAP = 0.03        # m between the gripper's tool frame and the top of the object hanging below it
WORLD = 'kitchen'
CAMERA_FRAME = 'head_plate_frame'
CAMERA_FOV = (1.0, 0.8)           # horizontal, vertical (rad)
CAMERA_RANGE = (0.4, 3.5)
JOINT_SPEED = 0.8                 # rad/s for interpolated arm motions
TURN_MIN = 0.5                    # rad; smaller heading changes are done while driving
LEG_MAX = 1.6                     # m; a longer sideways drive goes in legs (see navigate)
STORAGE_TOLERANCE = 0.05          # m; an object is in its storage if its centre is this close to its start
# Floor objects: only the PR2's square base (0.668 m) can touch them; the parked arms are above 1 m.
BASE_HALF = 0.34                  # m, half the base's side
ROUTE_MARGIN = 0.08               # m kept from the base's routes (Nav2 paths bend away from straight lines)
ODOMETER_STEP = 0.01              # m; the odometer counts base motion in steps of at least 1 cm (no jitter)
# After a drive: Nav2 reports the goal as reached as soon as the robot is within its tolerance, while
# the base may still be rolling (seen: 17 cm from the island pose at the report, 5.6 cm a few seconds
# later). navigate waits until the odometry says the base has stopped, for at most STOP_WAIT.
STOP_SPEED = 0.01                 # m/s; slower than this counts as stopped
STOP_TURN = 0.02                  # rad/s
STOP_STILL = 0.3                  # s the base must stay below both before it counts as stopped
STOP_WAIT = 3.0                   # s; navigate answers after this even if the base still moves
# Skills that need the battery (they drive or handle objects); with 0 % they fail with battery_empty.
# charge always works: the robot keeps a reserve to reach the charger.
POWERED_SKILLS = ('navigate', 'inspect', 'take_out', 'put_away', 'pick', 'place')
# Skills that end an inspection tour: the robot moves on to the task (remove_after_inspection).
TOUR_ENDERS = ('navigate', 'take_out', 'put_away', 'pick', 'place', 'charge')


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def quat_matrix(q):
    x, y, z, w = q.x, q.y, q.z, q.w
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def listing(names):
    """'the milk', 'the milk and the cheese', 'the milk, the cheese and the bread'."""
    names = [f'the {n}' for n in names]
    return names[0] if len(names) == 1 else ', '.join(names[:-1]) + ' and ' + names[-1]


def days_text(days):
    return f'{days} day' + ('' if days == 1 else 's')


def sweep_clearance(p, a, b, yaw, half=BASE_HALF, samples=101):
    """Signed distance from point p to the floor a square base (half side `half`, heading `yaw`)
    covers when it drives straight from a to b without turning; negative inside."""
    t = np.linspace(0.0, 1.0, samples)
    dx, dy = p[0] - (a[0] + t * (b[0] - a[0])), p[1] - (a[1] + t * (b[1] - a[1]))
    c, s = math.cos(yaw), math.sin(yaw)
    u, v = np.abs(c * dx + s * dy) - half, np.abs(-s * dx + c * dy) - half
    signed = np.hypot(np.maximum(u, 0.0), np.maximum(v, 0.0)) + np.minimum(np.maximum(u, v), 0.0)
    return float(np.min(signed))


class SkillError(Exception):
    """A skill could not be done; the message says why. A failure the behaviour tree reacts to has a
    `code` (item_gone, dropped, battery_empty): the message then starts with "<code>: " and the
    result JSON is {"reason": code, **details}."""

    def __init__(self, message, code=None, **details):
        super().__init__(f'{code}: {message}' if code else message)
        self.code, self.details = code, details


class Dropped(Exception):
    """Raised inside a drive when the carried object has just slipped out of the hand (variant flag
    drop_while_carrying); the drive is cancelled and navigate reports it."""

    def __init__(self, name, side, driven, total):
        super().__init__(name)
        self.name, self.side, self.driven, self.total = name, side, driven, total


class KitchenSkills(Node):
    def __init__(self):
        super().__init__('kitchen_skills')
        self.cb = ReentrantCallbackGroup()
        share = get_package_share_directory('kitchen_gazebo')
        with open(os.path.join(share, 'config', 'scene.yaml')) as f:
            scene = yaml.safe_load(f)
        # The scene variant (V0..V9, scene.yaml `variants`): which objects are not there, which facts
        # differ (dates, battery) and which situations to bring about during the run (`flags`).
        self.declare_parameter('variant', 'V0')
        self.scene = apply_variant(scene, self.get_parameter('variant').value)
        # Task planner (make_plan): its PDDL domain, and where the files of every call go (a folder per start).
        self.declare_parameter('log_dir', os.path.join(os.path.expanduser('~'), 'kitchen_bt_runs'))
        self.domain = os.path.join(share, 'config', 'breakfast.pddl')
        self.plan_folder = os.path.join(self.get_parameter('log_dir').value, time.strftime('plans_%Y%m%d_%H%M%S'))
        self.plan_calls = 0
        self.ready = threading.Event()
        self.call = threading.local()   # the skill call this thread runs: what was repeated in it (retried)
        # Simulated battery (scene.yaml `battery`): drained by the odometer (on_odom) and per object
        # handled (use_battery); charge sets it to 100. Counters since the start or the last charge.
        self.rates = self.scene['battery']
        self.battery_lock = threading.Lock()
        self.battery_level = float(self.scene['facts'].get('battery', 100))
        self.driven_since_charge, self.handled_since_charge, self.charged = 0.0, 0, False
        self.odometer, self.odo_anchor = 0.0, None   # metres the base has driven since the skills were ready
        self.odom = None       # newest odometry: x, y, yaw, speed, turn, received (on_odom)
        self.inspected = {}    # place -> what inspect found there: {'time', 'present', 'missing'}
        self.removed = set()   # objects removed from Gazebo during the run (remove_after_inspection)
        self.flags_done = set()
        # Named places to set things down (place `spot`): the island spots of table_layout
        # (seat_a.main, ..., seat_d.side, middle[0..4]) and the counter spot set_aside.
        self.spots = {}
        for group, spots in self.scene.get('table_layout', {}).items():
            items = enumerate(spots) if isinstance(spots, list) else spots.items()
            for key, xy in items:
                self.spots[f'{group}[{key}]' if isinstance(spots, list) else f'{group}.{key}'] = (xy, 'island')
        self.spots['set_aside'] = (self.scene['counter_spots']['set_aside'], 'counter')
        # What stands on the floor up to 25 cm high (x0, y0, x1, y1): the kitchen's parts (as for the map,
        # with the widened entrance) and the furniture. A dropped object must not land in them.
        with open(os.path.join(share, 'config', 'kitchen_footprints.json')) as f:
            parts = json.load(f)
        entrance = self.scene['entrance']
        for part in parts:
            if part['link'] == entrance['wall']:
                part['min'][0] = float(entrance['wall_starts_at_x'])
        self.floor_boxes = [(b['min'][0], b['min'][1], b['max'][0], b['max'][1]) for b in parts
                            if b['min'][2] < 0.25 and b['max'][2] > 0.01]
        for item in self.scene.get('furniture', {}).values():
            x, y, yaw = item['pose']
            hx, hy = item['size'][0] / 2, item['size'][1] / 2
            ex, ey = abs(math.cos(yaw)) * hx + abs(math.sin(yaw)) * hy, abs(math.sin(yaw)) * hx + abs(math.cos(yaw)) * hy
            self.floor_boxes.append((x - ex, y - ey, x + ex, y + ey))
        urdf = os.path.join(get_package_share_directory('pr2_description'), 'urdf', 'pr2_lab.urdf')
        self.head_pan_chain = Chain(urdf, 'base_footprint', 'head_pan_link')
        self.head_tilt_chain = Chain(urdf, 'base_footprint', 'head_tilt_link')
        self.park = {n: v for n, v in CONTROLLED_JOINTS.items()}

        self.tf = Buffer()
        self.tf_listener = TransformListener(self.tf, self)
        self.joints, self.objects, self.detected = {}, {}, {}
        self.carrying = None   # {'object', 'side', 'yaw'}: what is in which hand, and its yaw before
        # Joint states and object poses arrive at up to 500 Hz; only the newest one matters. A queue of
        # 10 let this Python node fall behind, and then even its TF was read 1-2 s late (tested).
        latest = QoSProfile(depth=1)
        self.create_subscription(JointState, '/joint_states', self.on_joints, latest, callback_group=self.cb)
        self.create_subscription(Odometry, '/odom', self.on_odom, latest, callback_group=self.cb)
        for obj in CARRIED_OBJECTS:
            self.create_subscription(TFMessage, f'/objects/{obj}/pose',
                                     lambda m, o=obj: self.on_object(o, m), latest, callback_group=self.cb)
        self.cmd = {j: self.create_publisher(Float64, f'/pr2/{j}/cmd_pos', 10) for j in CONTROLLED_JOINTS}
        self.hand = {(s, o, a): self.create_publisher(Empty, f'/pr2/{s}_gripper/{a}/{o}', 10)
                     for s in 'lr' for o in CARRIED_OBJECTS for a in ('attach', 'detach')}
        self.hand_state = {}   # (side, object) -> "attached" / "detached", as Gazebo reports it
        for side in 'lr':
            for obj in CARRIED_OBJECTS:
                self.create_subscription(String, f'/pr2/{side}_gripper/state/{obj}',
                                         lambda m, k=(side, obj): self.hand_state.__setitem__(k, m.data), 10,
                                         callback_group=self.cb)
        self.events = self.create_publisher(String, '/kitchen_skills/events', 10)
        # What the robot knows (kitchen_knowledge.py); the newest snapshot stays available to late subscribers.
        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        knowledge_pub = self.create_publisher(String, '/kitchen/knowledge', latched)
        self.knowledge = KitchenKnowledge(self.scene, lambda text: knowledge_pub.publish(String(data=text)))
        self.nav = ActionClient(self, NavigateToPose, 'navigate_to_pose', callback_group=self.cb)
        self.create_service(Skill, '/kitchen_skills/execute', self.execute, callback_group=self.cb)
        threading.Thread(target=self.release_objects, daemon=True).start()
        threading.Thread(target=self.load_planner, daemon=True).start()
        self.get_logger().info('kitchen skills: waiting for the robot and the objects')

    # ------------------------------------------------------------------ inputs
    def on_joints(self, msg):
        self.joints.update(zip(msg.name, msg.position))

    def on_odom(self, msg):
        """Odometer and battery: adds up the distance the base drives, in steps of at least 1 cm (so
        standing still does not count), from the moment the skills are ready. Also keeps the newest
        pose and speed for wait_stopped (the simulator's odometry is exact)."""
        pose, twist = msg.pose.pose, msg.twist.twist
        self.odom = {'x': pose.position.x, 'y': pose.position.y, 'yaw': yaw_of(pose.orientation),
                     'speed': math.hypot(twist.linear.x, twist.linear.y), 'turn': abs(twist.angular.z),
                     'received': time.monotonic()}
        if not self.ready.is_set():
            return
        here = (msg.pose.pose.position.x, msg.pose.pose.position.y)
        if self.odo_anchor is None:
            self.odo_anchor = here
            return
        step = math.dist(here, self.odo_anchor)
        if step >= ODOMETER_STEP:
            self.odo_anchor = here
            with self.battery_lock:
                self.odometer += step
                self.driven_since_charge += step
                self.battery_level = max(0.0, self.battery_level - step * float(self.rates['per_metre']))
                level = self.battery_level
            self.knowledge.set_robot(battery=level)

    def level(self):
        with self.battery_lock:
            return round(self.battery_level, 1)

    def use_battery(self):
        """Drains the battery for handling one object (take_out, put_away, pick, place); returns the level."""
        with self.battery_lock:
            self.battery_level = max(0.0, self.battery_level - float(self.rates['per_handling']))
            self.handled_since_charge += 1
        self.knowledge.set_robot(battery=self.level())
        return self.level()

    def on_object(self, name, msg):
        if name in self.removed:   # a late message from a model that is gone
            return
        for t in msg.transforms:
            if t.child_frame_id in (name, '') or len(msg.transforms) == 1:
                r = t.transform.rotation
                p = t.transform.translation
                c = np.array([p.x, p.y, p.z]) + quat_matrix(r) @ np.array(OBJECTS[name]['center'])
                self.objects[name] = {'center': c, 'yaw': yaw_of(r), 'up': quat_matrix(r)[2, 2],
                                      'stamp': time.time()}
                return

    def robot_pose(self, fresh=False):
        """Robot pose in the map (x, y, yaw). fresh=True: see transform()."""
        t = self.transform('base_footprint', fresh)
        return t.transform.translation.x, t.transform.translation.y, yaw_of(t.transform.rotation)

    def transform(self, frame, fresh=True):
        """map -> frame. This Python node can receive TF up to ~1.5 s late while the robot drives
        (tested: right after Nav2 reported the goal, the buffered pose was still 0.5 m behind). With
        fresh=True it waits (up to 5 s) until the transform stops changing: the robot has stopped,
        so the newest transform is then the current one."""
        last, t0 = None, time.time()
        while True:
            t = self.tf.lookup_transform('map', frame, Time())
            if not fresh:
                return t
            p, q = t.transform.translation, t.transform.rotation
            now = np.array([p.x, p.y, p.z, q.x, q.y, q.z, q.w])
            if last is not None and np.max(np.abs(now - last)) < 0.002:
                return t
            if time.time() - t0 > 5.0:
                return t
            last = now
            time.sleep(0.3)

    def wait_stopped(self, timeout=STOP_WAIT):
        """Waits until the odometry says the base has stopped (below STOP_SPEED and STOP_TURN for
        STOP_STILL, from odometry that is still arriving), at most `timeout` s. Returns (stopped,
        seconds waited, the last speed in m/s)."""
        t0, still_since = time.monotonic(), None   # monotonic: WSL's wall clock can step (seen: 4 s back)
        while True:
            now, odom = time.monotonic(), self.odom
            fresh = odom is not None and now - odom['received'] < 0.5
            if fresh and odom['speed'] < STOP_SPEED and odom['turn'] < STOP_TURN:
                still_since = still_since or now
                if now - still_since >= STOP_STILL:
                    return True, now - t0, odom['speed']
            else:
                still_since = None
            if now - t0 >= timeout:
                return False, now - t0, odom['speed'] if odom else float('nan')
            time.sleep(0.05)

    def odom_pose(self):
        """Robot pose in the map (x, y, yaw) from the newest odometry. The simulator's odometry is
        exact and arrives without the delay TF can have in this node; map -> odom is static (the
        frames coincide, kitchen_nav.launch.py), but is applied in case that changes."""
        o = self.odom
        t = self.tf.lookup_transform('map', 'odom', Time()).transform
        oyaw = yaw_of(t.rotation)
        c, s = math.cos(oyaw), math.sin(oyaw)
        return (t.translation.x + c * o['x'] - s * o['y'], t.translation.y + s * o['x'] + c * o['y'],
                wrap(oyaw + o['yaw']))

    def to_robot(self, p, pose=None):
        x, y, yaw = pose or self.robot_pose()
        dx, dy = p[0] - x, p[1] - y
        return np.array([math.cos(yaw) * dx + math.sin(yaw) * dy,
                         -math.sin(yaw) * dx + math.cos(yaw) * dy, p[2]])

    # ------------------------------------------------------------------ start-up
    def release_objects(self):
        """Harmonic welds every object to both hands when it appears; let them go once."""
        present = list(self.scene['objects'])   # the variant may leave some objects out
        while rclpy.ok() and not (self.joints and all(o in self.objects for o in present)):
            time.sleep(0.5)
        time.sleep(1.0)
        for _ in range(6):
            for (s, o, a), pub in self.hand.items():
                if a == 'detach':
                    pub.publish(Empty())
            time.sleep(0.3)
        time.sleep(2.0)
        lines = []
        for name, start in self.scene['objects'].items():
            c = self.objects[name]['center']
            lines.append(f'{name} {math.dist(c[:2], start[:2]) * 100:.1f} cm from its start pose')
        self.ready.set()
        variant = self.scene['variant']
        self.event('startup', {}, True, f'variant {variant["name"]} ({variant["description"]}); battery '
                   f'{self.level():.0f} %; objects released where they start: ' + ', '.join(lines),
                   {'variant': variant['name'], 'battery': self.level(), 'flags': self.scene['flags']})
        self.get_logger().info('kitchen skills ready')

    def load_planner(self):
        """Imports the planning library (kitchen_planner.py) ahead of the first make_plan: from the Windows
        drive that takes several seconds."""
        try:
            kitchen_planner.up_modules()
        except Exception as e:  # noqa: BLE001 - the other skills work without it
            self.get_logger().warning(f'task planner not available, make_plan will fail: {e!r}')

    # ------------------------------------------------------------------ service
    def execute(self, request, response):
        skills = {'move_torso': self.move_torso, 'park_arms': self.park_arms, 'look_at': self.look_at,
                  'navigate': self.navigate, 'detect': self.detect, 'pick': self.pick, 'place': self.place,
                  'take_out': self.take_out, 'put_away': self.put_away, 'inspect': self.inspect,
                  'battery': self.report_battery, 'charge': self.charge,
                  'object_pose': self.object_pose, 'state': self.state, 'make_plan': self.make_plan}
        result = {}
        self.call.retries = []
        try:
            params = json.loads(request.params_json or '{}')
            if request.skill not in skills:
                raise SkillError(f'unknown skill "{request.skill}" (known: {", ".join(skills)})')
            if not self.ready.wait(timeout=60):
                raise SkillError('the simulation is not ready (robot or objects missing)')
            if request.skill in POWERED_SKILLS and self.level() <= 0.0:
                raise SkillError('the battery is empty (0 %); the robot cannot drive or handle objects until it has '
                                 'charged (skill charge)', 'battery_empty', level=0.0)
            self.bring_about_variant(request.skill, params)
            message, result = skills[request.skill](params)
            response.success, response.message = True, message
        except SkillError as e:
            result = {'reason': e.code, **e.details} if e.code else {}
            response.success, response.message = False, str(e)
        except Exception as e:  # noqa: BLE001 - report, don't crash the server
            result = {}
            response.success, response.message = False, f'internal error: {e!r}'
        if self.call.retries:
            result['retries'] = self.call.retries
        response.result_json = json.dumps(result)
        try:   # the robot's state after every skill (held object, battery), into the knowledge
            self.knowledge.set_robot(battery=self.level(), held=(self.carrying or {}).get('object'))
        except Exception as e:  # noqa: BLE001
            self.get_logger().error(f'knowledge update failed: {e!r}')
        self.event(request.skill, request.params_json, response.success, response.message, result)
        return response

    def retried(self, what):
        """Notes a step that had to be repeated inside the running skill (its result's `retries`)."""
        notes = getattr(self.call, 'retries', None)
        if notes is not None:
            notes.append(what)

    def event(self, skill, params, success, message, result=None):
        self.events.publish(String(data=json.dumps({'time': time.time(), 'skill': skill, 'params': params,
                                                    'success': success, 'message': message,
                                                    'result': result or {}})))
        self.get_logger().info(f'[{skill}] {"ok" if success else "FAILED"}: {message}')

    # ------------------------------------------------------------------ variants
    def bring_about_variant(self, skill, params):
        """remove_after_inspection (scene.yaml flags): the object disappears from Gazebo when the robot
        moves on to the task (a skill that drives or handles objects) after inspecting its storage
        place, so the inspection saw it; at the latest when it is to be taken out."""
        name = self.scene['flags'].get('remove_after_inspection')
        if not name or 'remove_after_inspection' in self.flags_done or skill not in TOUR_ENDERS:
            return
        place = self.scene['storage'][name]['place']
        if place not in self.inspected and not (skill == 'take_out' and params.get('object') == name):
            return
        self.flags_done.add('remove_after_inspection')
        if not self.in_storage(name):   # already taken out (or never there): nothing to remove
            return
        where = self.scene['storage'][name]['name']
        try:
            self.gz_service('remove', 'gz.msgs.Entity', f'name: "{name}" type: MODEL', f'remove the {name}')
        except SkillError as e:
            self.event('variant', {}, False, f'could not remove the {name} for variant '
                       f'{self.scene["variant"]["name"]}: {e}')
            return
        self.removed.add(name)
        self.objects.pop(name, None)
        self.detected.pop(name, None)
        when = (f'after the inspection of {where}' if place in self.inspected
                else f'before it is taken out ({where} was not inspected)')
        self.event('variant', {}, True, f'variant {self.scene["variant"]["name"]}: removed the {name} from {where} '
                   f'{when}, as the robot moves on ({skill})', {'removed': name})

    # ------------------------------------------------------------------ joints
    def command(self, values):
        for name, value in values.items():
            self.cmd[name].publish(Float64(data=float(value)))

    def wait_joints(self, targets, tolerance, timeout):
        t0 = time.time()
        while time.time() - t0 < timeout:
            errors = {n: abs(self.joints.get(n, 1e9) - v) for n, v in targets.items()}
            if max(errors.values()) < tolerance:
                return None
            time.sleep(0.05)
        worst = max(errors, key=errors.get)
        return worst, errors[worst]

    def move_arm(self, side, goal, what):
        """Moves one arm to `goal` (joint values) along a straight line in joint space."""
        names = ARM_JOINTS[side]
        q0 = np.array([self.joints[n] for n in names])
        q1 = np.array([goal[n] for n in names])
        for i, n in enumerate(names):   # continuous joints: go the short way round
            if 'roll' in n and n.endswith(('forearm_roll_joint', 'wrist_roll_joint')):
                q1[i] = q0[i] + wrap(q1[i] - q0[i])
        duration = max(1.0, float(np.max(np.abs(q1 - q0))) / JOINT_SPEED)
        steps = int(duration * 25)
        for k in range(1, steps + 1):
            s = k / steps
            s = s * s * (3 - 2 * s)
            self.command(dict(zip(names, q0 + (q1 - q0) * s)))
            time.sleep(duration / steps)
        stuck = self.wait_joints(dict(zip(names, q1)), 0.04, 4.0)
        if stuck:
            raise SkillError(f'{SIDE_NAME[side]} arm did not reach {what}: {stuck[0]} stopped '
                             f'{stuck[1]:.2f} rad short (blocked by something?)')
        return duration

    # ------------------------------------------------------------------ skills
    def state(self, _p):
        x, y, yaw = self.robot_pose()
        return 'current state', {'robot': [x, y, yaw], 'torso': self.joints.get('torso_lift_joint'),
                                 'carrying': (self.carrying or {}).get('object'),
                                 'detected': sorted(self.detected), 'battery': self.level(),
                                 'odometer_m': round(self.odometer, 2), 'inspected': sorted(self.inspected),
                                 'removed': sorted(self.removed)}

    def move_torso(self, p):
        height = float(p.get('height', self.scene['torso_height']))
        if not 0.0 <= height <= 0.33:
            raise SkillError(f'torso height {height} m is outside its range 0-0.33 m')
        start, t0 = self.joints['torso_lift_joint'], time.time()
        self.command({'torso_lift_joint': height})
        stuck = self.wait_joints({'torso_lift_joint': height}, 0.01, abs(height - start) / 0.013 * 1.5 + 5)
        if stuck:
            raise SkillError(f'torso stopped {stuck[1] * 100:.1f} cm short of {height:.2f} m')
        return (f'torso moved from {start:.2f} m to {height:.2f} m in {time.time() - t0:.0f} s '
                f'(the PR2 torso moves 1.3 cm/s)'), {'height': height}

    def park_arms(self, _p):
        for side in 'rl':
            self.move_arm(side, {n: self.park[n] for n in ARM_JOINTS[side]}, 'the park pose')
            self.command({f'{side}_gripper_l_finger_joint': GRIPPER_CLOSED})
        return 'right and left arm parked', {}

    def look_at(self, p):
        target = np.array([float(p['x']), float(p['y']), float(p['z'])])
        torso = self.joints.get('torso_lift_joint', 0.0)
        t = self.to_robot(target, self.robot_pose(fresh=True))
        pan_axis = self.head_pan_chain.fk({'torso_lift_joint': torso})[:3, 3]
        pan = max(-2.8, min(2.8, math.atan2(t[1] - pan_axis[1], t[0] - pan_axis[0])))
        tilt_axis = self.head_tilt_chain.fk({'torso_lift_joint': torso, 'head_pan_joint': pan})[:3, 3]
        horizontal = math.hypot(t[0] - tilt_axis[0], t[1] - tilt_axis[1])
        tilt = max(-0.37, min(1.29, math.atan2(tilt_axis[2] - t[2], horizontal)))
        self.command({'head_pan_joint': pan, 'head_tilt_joint': tilt})
        stuck = self.wait_joints({'head_pan_joint': pan, 'head_tilt_joint': tilt}, 0.02, 5.0)
        if stuck:
            raise SkillError(f'head did not reach its target ({stuck[0]} {stuck[1]:.2f} rad off)')
        time.sleep(0.3)  # let the TF of the head catch up before anyone looks through it
        return (f'head turned to ({target[0]:.2f}, {target[1]:.2f}, {target[2]:.2f}): '
                f'pan {math.degrees(pan):.0f} deg, tilt {math.degrees(tilt):.0f} deg down'), {'pan': pan, 'tilt': tilt}

    def detect(self, p):
        name = p['object']
        if name not in self.objects:
            raise SkillError(f'there is no {name} in the scene')
        cam = self.transform(CAMERA_FRAME)
        rot = quat_matrix(cam.transform.rotation)
        origin = np.array([cam.transform.translation.x, cam.transform.translation.y, cam.transform.translation.z])
        obj = self.objects[name]
        v = rot.T @ (obj['center'] - origin)   # object centre in the camera frame (x forward)
        distance = float(np.linalg.norm(v))
        h, vert = math.degrees(math.atan2(v[1], v[0])), math.degrees(math.atan2(v[2], v[0]))
        half_h, half_v = math.degrees(CAMERA_FOV[0] / 2), math.degrees(CAMERA_FOV[1] / 2)
        if v[0] <= 0:
            reason = f'{name} is behind the camera'
        elif abs(h) > half_h:
            reason = (f'{name} is {abs(h) - half_h:.0f} deg {"left" if h > 0 else "right"} of the camera\'s '
                      f'field of view (the head points elsewhere)')
        elif abs(vert) > half_v:
            reason = f'{name} is {abs(vert) - half_v:.0f} deg {"above" if vert > 0 else "below"} the field of view'
        elif not CAMERA_RANGE[0] <= distance <= CAMERA_RANGE[1]:
            reason = f'{name} is {distance:.2f} m away, outside the camera range {CAMERA_RANGE[0]}-{CAMERA_RANGE[1]} m'
        else:
            c = obj['center']
            self.detected[name] = {'x': float(c[0]), 'y': float(c[1]), 'z': float(c[2]), 'yaw': float(obj['yaw'])}
            return (f'saw the {name} at ({c[0]:.2f}, {c[1]:.2f}, {c[2]:.2f}), {distance:.2f} m from the camera, '
                    f'{abs(h):.0f} deg {"left" if h > 0 else "right"} of the view centre'), self.detected[name]
        self.detected.pop(name, None)
        raise SkillError(f'{name} not seen: {reason}')

    def navigate(self, p):
        if 'to' in p:
            if p['to'] not in self.scene['standing_poses']:
                raise SkillError(f'unknown place "{p["to"]}" (known: {", ".join(self.scene["standing_poses"])})')
            x, y, yaw = self.scene['standing_poses'][p['to']]
            label = f'the {p["to"]}'
        else:
            x, y, yaw, label = float(p['x']), float(p['y']), float(p['yaw']), 'the goal'
        if not self.nav.wait_for_server(timeout_sec=10.0):
            raise SkillError('Nav2 is not running (no navigate_to_pose action server)')
        sx, sy, syaw = self.robot_pose()
        tx, ty = self.scene['turn_point']
        (x0, x1), (y0, y1) = self.scene['kitchen_area']['x'], self.scene['kitchen_area']['y']
        steps = [(f'drive to {label}', (x, y, yaw))]
        if not (x0 <= sx <= x1 and y0 <= sy <= y1):
            # From outside, Nav2 may turn the robot anywhere on the way in; it gets its final
            # heading at the aisle centre, the one place inside where it can turn.
            steps = [('drive into the kitchen to the aisle centre and turn there', (tx, ty, yaw)),
                     (f'drive to {label}', (x, y, yaw))]
        elif abs(wrap(yaw - syaw)) > TURN_MIN:
            steps = [('go to the aisle centre', (tx, ty, syaw)),
                     (f'turn {abs(math.degrees(wrap(yaw - syaw))):.0f} deg there', (tx, ty, yaw)),
                     (f'drive to {label}', (x, y, yaw))]
        else:
            # Nav2 got stuck on long sideways drives along the counters (from the oven or the cupboard to
            # the fridge: no progress for 80 s to over 3 minutes), while those up to 1.6 m went smoothly
            # (7-8 s): a longer sideways drive goes in equal legs along the straight line.
            dx, dy = x - sx, y - sy
            ahead, aside = dx * math.cos(syaw) + dy * math.sin(syaw), dy * math.cos(syaw) - dx * math.sin(syaw)
            legs = math.ceil(math.hypot(dx, dy) / LEG_MAX)
            if abs(aside) > abs(ahead) and legs > 1:
                steps = [(f'drive to {label}, leg {k} of {legs}', (sx + dx * k / legs, sy + dy * k / legs, yaw))
                         for k in range(1, legs)] + [(f'drive to {label}, leg {legs} of {legs}', (x, y, yaw))]
        t0, done, odo0 = time.time(), [], self.odometer
        watch = self.drop_watch(p, (x, y), (sx, sy), steps)
        try:
            for what, (gx, gy, gyaw) in steps:
                self.nav_goal(gx, gy, gyaw, what, watch)
                done.append(what)
        except Dropped as d:
            self.knowledge.gone(d.name, 'navigate: dropped')   # no longer kept anywhere the robot takes it from
            raise self.dropped_error(d, label) from None
        # Nav2 reports success within its goal tolerance, possibly while the base still rolls: the
        # answer waits until the base has stopped, and the distance is measured after that.
        stopped, settle, speed = self.wait_stopped()
        ex, ey, eyaw = self.odom_pose()
        error = math.dist((ex, ey), (x, y))
        heading_error = abs(math.degrees(wrap(eyaw - yaw)))
        driven, level = self.odometer - odo0, self.level()
        why = (' (a heading change of more than 30 deg needs the aisle centre: turning with parked arms '
               'sweeps a 0.81 m circle)' if len(steps) > 1 else '')
        if ', leg ' in steps[0][0]:
            why = f' (a sideways drive longer than {LEG_MAX} m goes in legs: Nav2 gets stuck on longer ones)'
        if steps[0][0].startswith('drive into'):
            why = (' (the robot came from outside the kitchen; turning with parked arms sweeps a 0.81 m '
                   'circle, which inside only fits at the aisle centre)')
        took = time.time() - t0
        rest = (f'stopped {error * 100:.1f} cm and {heading_error:.0f} deg from the standing pose' if stopped else
                f'{error * 100:.1f} cm from the standing pose and still moving ({speed:.2f} m/s) '
                f'{settle:.0f} s after Nav2 reported the goal reached')
        return (f'reached {label} in {took:.0f} s: {", ".join(done)}{why}; {rest}; drove {driven:.1f} m, '
                f'battery {level:.0f} %'), {
                    'pose': [ex, ey, eyaw], 'error_m': error, 'heading_error_deg': round(heading_error, 1),
                    'stopped': stopped, 'settle_s': round(settle, 2), 'steps': done, 'time_s': round(took, 1),
                    'driven_m': round(driven, 2), 'battery': level}

    def drop_watch(self, p, goal_xy, start_xy, steps):
        """drop_while_carrying (scene.yaml flags): if the robot carries that object on a drive to the
        island, returns a check for nav_goal that releases the hand's joint once the robot has driven
        half the way (straight-line length of the drive's steps), then raises Dropped. Once per run."""
        name = self.scene['flags'].get('drop_while_carrying')
        to_island = p.get('to') == 'island' or math.dist(goal_xy, self.scene['standing_poses']['island'][:2]) < 0.3
        if (not name or 'drop_while_carrying' in self.flags_done or not to_island
                or not self.carrying or self.carrying['object'] != name):
            return None
        points = [start_xy] + [g[:2] for _, g in steps]
        total = sum(math.dist(a, b) for a, b in zip(points, points[1:]))
        if total < 0.5:   # already (nearly) there: no drive to drop it on
            return None
        odo0, side, yaw = self.odometer, self.carrying['side'], self.carrying['yaw']

        def watch():
            driven = self.odometer - odo0
            if driven < total / 2:
                return
            self.flags_done.add('drop_while_carrying')
            # Paused, so the robot's pose is exact and nothing moves while the object changes place.
            self.pause(True)
            try:
                robot = self.robot_pose(fresh=True)
                hand = self.transform(f'{side}_gripper_tool_frame').transform.translation
                spot = self.landing_spot(name, side, robot, (hand.x, hand.y))
                if not self.hand_joint(side, name, 'detach'):
                    self.get_logger().error(f'variant: the {SIDE_NAME[side]} hand did not let go of the {name}')
                    return
                self.carrying = None
                self.detected.pop(name, None)
                if spot:   # else it falls straight down from the hand
                    self.set_pose(name, self.origin_for(name, spot['xy'], 0.0), yaw)
            finally:
                self.pause(False)
            where = (f'onto the floor at ({spot["xy"][0]:.2f}, {spot["xy"][1]:.2f}), {spot["clearance_m"]:.2f} m from '
                     f'the robot\'s routes' if spot else 'straight down (no free spot off the robot\'s routes nearby)')
            self.event('variant', {}, True, f'variant {self.scene["variant"]["name"]}: released the {name} from the '
                       f'{SIDE_NAME[side]} hand {driven:.1f} m into the {total:.1f} m drive to the island, '
                       f'{where}', {'dropped': name, 'spot': spot})
            raise Dropped(name, side, driven, total)
        return watch

    def drive_routes(self, robot=None):
        """The straight drives the navigate skill makes, as (start, end, heading): from every standing pose
        (and from `robot`, x y yaw) to the aisle centre with its own heading, and to every standing pose
        of the same heading (no turn needed). The other part of every drive is the turn at the aisle centre."""
        poses = [tuple(v) for v in self.scene['standing_poses'].values()]
        centre = tuple(self.scene['turn_point'])
        routes = []
        for sx, sy, syaw in poses + ([tuple(robot)] if robot else []):
            routes.append(((sx, sy), centre, syaw))
            routes += [((sx, sy), (qx, qy), syaw) for qx, qy, qyaw in poses
                       if abs(wrap(qyaw - syaw)) <= TURN_MIN and math.dist((sx, sy), (qx, qy)) > 0.01]
        return routes

    def route_clearance(self, p, routes):
        """How far p is from the floor the robot's base covers on `routes` and turning at the aisle centre."""
        turning = math.dist(p, self.scene['turn_point']) - BASE_HALF * math.sqrt(2)
        return min([turning] + [sweep_clearance(p, a, b, yaw) for a, b, yaw in routes])

    def floor_free(self, p, radius):
        """True if a floor object of `radius` at p is inside the kitchen and clear of furniture and walls."""
        (x0, x1), (y0, y1) = self.scene['kitchen_area']['x'], self.scene['kitchen_area']['y']
        if not (x0 + radius <= p[0] <= x1 - radius and y0 + radius <= p[1] <= y1 - radius):
            return False
        return all(math.hypot(max(bx0 - p[0], 0, p[0] - bx1), max(by0 - p[1], 0, p[1] - by1)) >= radius + 0.02
                   for bx0, by0, bx1, by1 in self.floor_boxes)

    def landing_spot(self, name, side, robot, hand_xy):
        """Where an object that slips out of the hand on `side` ends up: beside the robot's base on that
        side, at the free floor spot nearest below the hand that is ROUTE_MARGIN off every route of the
        base (drive_routes, from the robot's pose too), so the robot does not drive over it afterwards.
        Returns {'xy', 'clearance_m', 'from_hand_m'}, or None if no spot within 1.2 m qualifies."""
        radius = math.hypot(*OBJECTS[name]['size'][:2]) / 2
        s = 1.0 if side == 'l' else -1.0
        rx, ry, ryaw = robot
        c, sn = math.cos(ryaw), math.sin(ryaw)
        candidates = []
        for fx in np.arange(-0.8, 0.801, 0.05):                       # along the robot, back to front
            for fy in np.arange(BASE_HALF + radius + 0.03, 1.2, 0.05):  # out from the base on the hand side
                p = (rx + c * fx - sn * s * fy, ry + sn * fx + c * s * fy)
                candidates.append((math.dist(p, hand_xy), p))
        routes = self.drive_routes(robot)
        for d, p in sorted(candidates):
            if not self.floor_free(p, radius):
                continue
            clearance = self.route_clearance(p, routes) - radius
            if clearance >= ROUTE_MARGIN:
                return {'xy': [float(p[0]), float(p[1])], 'clearance_m': round(clearance, 3),
                        'from_hand_m': round(d, 3)}
        return None

    def dropped_error(self, d, label):
        """The SkillError for an object that slipped out of the hand on the way: where it ended up."""
        time.sleep(0.5)
        self.wait_still(d.name, timeout=4.0)
        rx, ry, ryaw = self.robot_pose(fresh=True)
        obj = self.objects[d.name]
        c, upright = obj['center'], bool(obj['up'] > 0.9)
        on_floor = c[2] - OBJECTS[d.name]['size'][2] / 2 < 0.05 or not upright and c[2] < 0.15
        lies = (f'it lies on the floor at ({c[0]:.2f}, {c[1]:.2f}), {"upright" if upright else "on its side"}'
                if on_floor else f'it is at ({c[0]:.2f}, {c[1]:.2f}, {c[2]:.2f})')
        # Where it is against the robot (x forward, y left) and against the base's routes from here on.
        rel = self.to_robot((c[0], c[1], 0.0), (rx, ry, ryaw))
        clearance = (self.route_clearance((c[0], c[1]), self.drive_routes((rx, ry, ryaw)))
                     - math.hypot(*OBJECTS[d.name]['size'][:2]) / 2)
        side_word = 'left' if rel[1] > 0 else 'right'
        off = (f'off the robot\'s routes ({clearance:.2f} m from the floor its base drives over)' if clearance > 0
               else f'on the robot\'s route ({-clearance:.2f} m inside the floor its base drives over)')
        return SkillError(f'{d.name} slipped out of the {SIDE_NAME[d.side]} hand {d.driven:.1f} m into the '
                          f'{d.total:.1f} m drive to {label} (about halfway); the robot stopped at ({rx:.2f}, {ry:.2f}) '
                          f'and holds nothing now. {lies[0].upper() + lies[1:]}, beside the robot on its {side_word} '
                          f'({abs(rel[1]):.2f} m to the side, {abs(rel[0]):.2f} m {"ahead" if rel[0] > 0 else "behind"} '
                          f'of its centre), {off}', 'dropped', object=d.name,
                          position=[float(v) for v in c], upright=upright, on_floor=bool(on_floor),
                          robot=[rx, ry, ryaw], relative=[float(rel[0]), float(rel[1])],
                          route_clearance_m=round(clearance, 3), off_routes=bool(clearance > 0),
                          driven_m=round(d.driven, 2), drive_m=round(d.total, 2))

    def nav_goal(self, x, y, yaw, what, watch=None):
        """One Nav2 goal. `watch` (optional) is called while the robot drives; if it raises Dropped, the
        goal is cancelled, the robot stops, and Dropped is passed on."""
        goal = NavigateToPose.Goal()
        goal.pose = PoseStamped()
        goal.pose.header.frame_id = 'map'
        goal.pose.pose.position.x, goal.pose.pose.position.y = x, y
        goal.pose.pose.orientation.z, goal.pose.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        # Nav2 refuses goals while its nodes are inactive. Under load at start-up its lifecycle manager
        # can miss a heartbeat and restart them all (seen in WSL: back after ~10 s), so a refused goal
        # is sent again for up to 30 s.
        t_send, sent = time.time(), 0
        while True:
            send = self.nav.send_goal_async(goal)
            sent += 1
            if self.wait_future(send, 10.0) and send.result().accepted:
                break
            if time.time() - t_send > 30.0:
                self.retried(f'Nav2 goal "{what}": refused {sent} times')
                raise SkillError(f'Nav2 refused the goal "{what}" for 30 s (is navigation active?)')
            time.sleep(1.0)
        if sent > 1:
            self.retried(f'Nav2 goal "{what}": accepted at attempt {sent} '
                         f'({time.time() - t_send:.0f} s after the first)')
        handle = send.result()
        result = handle.get_result_async()
        t0 = time.time()
        while not result.done():
            if time.time() - t0 > 180.0:
                handle.cancel_goal_async()
                raise SkillError(f'navigation step "{what}" took longer than 3 minutes and was cancelled')
            if watch is not None:
                try:
                    watch()
                except Dropped:
                    handle.cancel_goal_async()
                    self.wait_future(result, 10.0)
                    raise
            time.sleep(0.05)
        status = result.result().status
        if status != 4:   # action_msgs/GoalStatus.STATUS_SUCCEEDED
            x0, y0, _ = self.robot_pose()
            raise SkillError(f'navigation step "{what}" failed (Nav2 status {status}); the robot stopped at '
                             f'({x0:.2f}, {y0:.2f}), {math.dist((x0, y0), (x, y)):.2f} m from the goal')

    @staticmethod
    def wait_future(future, timeout):
        t0 = time.time()
        while not future.done():
            if time.time() - t0 > timeout:
                return False
            time.sleep(0.05)
        return True

    # ------------------------------------------------------------------ carrying
    def check_reach(self, point, what, pose=None, limit=True):
        """Raises SkillError, saying why, if `point` (map) is not where the robot can take or put things.
        limit=False leaves out the 0.85 m reach (the island spots of table_layout, a simulation
        assumption); in front of the robot and the height are checked either way."""
        rel = self.to_robot(point, pose)
        distance = math.hypot(rel[0], rel[1])
        if rel[0] < MIN_FRONT:
            side = 'behind' if rel[0] < 0 else ('left of' if rel[1] > 0 else 'right of')
            raise SkillError(f'{what} is {side} the robot ({rel[0]:.2f} m forward, {rel[1]:.2f} m to the side); '
                             f'it can only take or put things in front of it')
        if limit and distance > REACH:
            raise SkillError(f'{what} is {distance:.2f} m from the robot centre, beyond its {REACH:.2f} m reach '
                             f'({distance - REACH:.2f} m too far; the robot must stand closer)')
        if not SURFACE_HEIGHTS[0] <= point[2] <= SURFACE_HEIGHTS[1] + 0.3:
            raise SkillError(f'{what} is at {point[2]:.2f} m height; it can only reach surfaces '
                             f'{SURFACE_HEIGHTS[0]}-{SURFACE_HEIGHTS[1]} m high')
        return distance

    def hand_joint(self, side, name, action, timeout=2.0):
        """Attaches the object to a hand or detaches it, and waits until Gazebo confirms. Moving an
        object that was still attached made the joint fling it over (tested)."""
        want = 'attached' if action == 'attach' else 'detached'
        self.hand_state.pop((side, name), None)
        t0 = time.time()
        while time.time() - t0 < timeout:
            self.hand[(side, name, action)].publish(Empty())
            for _ in range(5):
                time.sleep(0.02)
                if self.hand_state.get((side, name)) == want:
                    return True
        return False

    def gz_service(self, service, reqtype, req, what):
        """Calls a Gazebo service (gz CLI); raises SkillError, saying what failed, if it does not answer true.

        Gazebo now and then lets a call time out (seen once in 30 hand-offs); such calls are repeated
        up to two more times. A call that Gazebo answers with false is not repeated."""
        for attempt in range(3):
            try:
                out = subprocess.run(['gz', 'service', '-s', f'/world/{WORLD}/{service}', '--reqtype', reqtype,
                                      '--reptype', 'gz.msgs.Boolean', '--timeout', '3000', '--req', req],
                                     capture_output=True, text=True, timeout=10)
            except (OSError, subprocess.TimeoutExpired) as e:
                raise SkillError(f'could not {what} in the simulator: {e}') from e
            if 'data: true' in out.stdout:
                if attempt:
                    self.retried(f'simulator call to {what}: answered at attempt {attempt + 1} '
                                 f'(timed out before)')
                return
            answer = (out.stdout + out.stderr).strip()
            if 'timed out' not in answer.lower():
                break
            self.retried(f'simulator call to {what}: timed out at attempt {attempt + 1}')
        raise SkillError(f'the simulator refused to {what}: {answer[:200]}'
                         + (f' (tried {attempt + 1} times)' if attempt else ''))

    def set_pose(self, name, position, yaw):
        """Moves a model in Gazebo (service /world/kitchen/set_pose)."""
        req = (f'name: "{name}", position: {{x: {position[0]:.4f}, y: {position[1]:.4f}, z: {position[2]:.4f}}}, '
               f'orientation: {{x: 0, y: 0, z: {math.sin(yaw / 2):.6f}, w: {math.cos(yaw / 2):.6f}}}')
        self.gz_service('set_pose', 'gz.msgs.Pose', req, f'move the {name}')

    def pause(self, paused):
        self.gz_service('control', 'gz.msgs.WorldControl', f'pause: {"true" if paused else "false"}',
                        'pause the simulation' if paused else 'resume the simulation')

    def origin_for(self, name, centre_xy, top):
        """Model origin that puts the object upright on a surface whose top is at `top`."""
        geom = OBJECTS[name]
        return np.array([centre_xy[0], centre_xy[1], top + geom['size'][2] / 2 - geom['center'][2] + 0.003])

    def wait_still(self, name, timeout=3.0):
        t0, last = time.time(), None
        while time.time() - t0 < timeout:
            time.sleep(0.25)
            c = self.objects[name]['center'].copy()
            if last is not None and np.linalg.norm(c - last) < 0.001:
                return
            last = c

    def pick(self, p):
        """Takes a seen object from a surface into the hand on its side (the arms stay parked)."""
        name = p['object']
        if self.carrying:
            raise SkillError(f'the {SIDE_NAME[self.carrying["side"]]} hand already holds the '
                             f'{self.carrying["object"]}; the robot carries one object at a time')
        if name not in self.detected:
            raise SkillError(f'the {name} has not been seen yet; the robot must detect it before taking it')
        obj = self.objects[name]
        seen = np.array([self.detected[name][k] for k in ('x', 'y', 'z')])
        if np.linalg.norm(obj['center'] - seen) > 0.05:
            moved = np.linalg.norm(obj['center'][:2] - seen[:2])
            self.detected.pop(name, None)
            raise SkillError(f'the {name} is no longer where the robot saw it (moved {moved * 100:.0f} cm); '
                             f'it must look again')
        robot = self.robot_pose(fresh=True)
        distance = self.check_reach(obj['center'], f'the {name}', robot)
        side = p.get('arm') or self.scene.get('arm', 'l')
        time.sleep(HANDOVER_DELAY)
        self.into_hand(name, side)
        self.knowledge.taken_from_island(name)
        level = self.use_battery()
        return (f'took the {name} from {distance:.2f} m in front of it (within its {REACH:.2f} m reach) '
                f'into its {SIDE_NAME[side]} hand (the lab\'s plan carries everything with the '
                f'{SIDE_NAME[side]} arm)'), {'arm': side, 'distance_m': distance, 'battery': level}

    def into_hand(self, name, side):
        """Moves the object into the hand on `side` and lets the hand hold it."""
        obj = self.objects[name]
        # Just below the parked gripper, at the side of the robot: clear of the torso, the base and
        # the gripper's fingers, so nothing touches the object while the hand holds it.
        hand = self.transform(f'{side}_gripper_tool_frame').transform.translation
        geom = OBJECTS[name]
        centre = np.array([hand.x, hand.y, hand.z - HAND_GAP - geom['size'][2] / 2])
        # Hand-off with the simulation paused, so the object does not fall before the hand holds it.
        self.pause(True)
        try:
            self.set_pose(name, centre - np.array(geom['center']), obj['yaw'])
            held = self.hand_joint(side, name, 'attach')
        finally:
            self.pause(False)
        if not held:
            raise SkillError(f'the {SIDE_NAME[side]} hand did not take hold of the {name} '
                             f'(no confirmation from the simulator)')
        time.sleep(0.5)
        off = np.linalg.norm(self.objects[name]['center'] - centre)
        if off > 0.05:
            self.hand_joint(side, name, 'detach')
            raise SkillError(f'the {name} did not stay in the {SIDE_NAME[side]} hand ({off * 100:.0f} cm off)')
        self.carrying = {'object': name, 'side': side, 'yaw': obj['yaw']}
        self.detected.pop(name, None)   # it has moved; the old observation is stale

    def at_storage(self, name, verb):
        """Checks that the robot stands at the storage place of `name`; returns (storage, robot pose)."""
        if name not in self.scene.get('storage', {}):
            raise SkillError(f'the {name} has no storage place (known: {", ".join(self.scene["storage"])})')
        store = self.scene['storage'][name]
        x, y, yaw = self.scene['standing_poses'][store['place']]
        rx, ry, ryaw = robot = self.robot_pose(fresh=True)
        off, turn = math.dist((rx, ry), (x, y)), abs(math.degrees(wrap(ryaw - yaw)))
        if off > 0.2 or turn > 15:
            raise SkillError(f'the robot must stand in front of {store["name"]} to {verb} the {name}: '
                             f'it is {off:.2f} m from that spot and turned {turn:.0f} deg away from it')
        return store, robot

    # ------------------------------------------------------------------ storage, inspection, battery
    def in_storage(self, name):
        """True if the object is in the simulation and still at its storage pose (scene.yaml objects)."""
        if name not in self.scene['objects'] or name in self.removed or name not in self.objects:
            return False
        if self.carrying and self.carrying['object'] == name:
            return False
        start = np.array(self.scene['objects'][name][:3]) + np.array(OBJECTS[name]['center'])
        return float(np.linalg.norm(self.objects[name]['center'] - start)) <= STORAGE_TOLERANCE

    def where_is(self, name):
        """Where an object that is not in its storage is, in words; None if it is not in the kitchen."""
        if self.carrying and self.carrying['object'] == name:
            return f'in the robot\'s {SIDE_NAME[self.carrying["side"]]} hand'
        if name not in self.objects or name in self.removed:
            return None
        c = self.objects[name]['center']
        if c[2] - OBJECTS[name]['size'][2] / 2 < 0.05:
            return f'on the floor at ({c[0]:.2f}, {c[1]:.2f})'
        return f'at ({c[0]:.2f}, {c[1]:.2f}, {c[2]:.2f})'

    def inspect(self, p):
        """Drives to a storage place, looks into it for `inspect_time` and says which of the objects kept
        there (scene.yaml storage) are there and which are missing."""
        place = p.get('place') or p.get('to')
        expected = [o for o, s in self.scene['storage'].items() if s['place'] == place]
        if not expected:
            places = list(dict.fromkeys(s['place'] for s in self.scene['storage'].values()))
            raise SkillError(f'nothing is kept at "{place}" (places where things are kept: {", ".join(places)})')
        store = self.scene['storage'][expected[0]]['name']
        x, y, yaw = self.scene['standing_poses'][place]
        rx, ry, ryaw = self.robot_pose(fresh=True)
        there = math.dist((rx, ry), (x, y)) <= 0.2 and abs(math.degrees(wrap(ryaw - yaw))) <= 15   # as at_storage
        drive = None if there else self.navigate({'to': place})[1]
        wait = float(self.scene.get('inspect_time', 3.0))
        time.sleep(wait)
        present = [o for o in expected if self.in_storage(o)]
        missing = [o for o in expected if o not in present]
        where = {o: self.where_is(o) or 'not in the kitchen' for o in missing}
        self.inspected[place] = {'time': time.time(), 'present': present, 'missing': missing}
        self.knowledge.inspected(place, present, missing)
        found = []
        if present:
            found.append(f'{listing(present)} {"is" if len(present) == 1 else "are"} there')
        for o in missing:   # where it is instead, if the robot can tell (in its hand, set down somewhere)
            found.append(f'the {o} is missing' + (f' (it is {self.where_is(o)})' if self.where_is(o) else ''))
        came = (f'after driving there: {drive["time_s"]:.0f} s, {drive["driven_m"]:.1f} m' if drive
                else 'it stood there already')
        return f'looked into {store} for {wait:.0f} s ({came}): {"; ".join(found)}', {
                    'place': place, 'name': store, 'expected': expected, 'present': present, 'missing': missing,
                    'missing_where': where, 'battery': self.level()}

    def report_battery(self, _p):
        level, low_at = self.level(), float(self.rates.get('low', 20))
        with self.battery_lock:
            driven, handled = self.driven_since_charge, self.handled_since_charge
        low = level < low_at
        since = 'since the last charge' if self.charged else 'since the start'
        return (f'battery at {level:.0f} %{f", low (below {low_at:.0f} %)" if low else ""}: {driven:.1f} m driven '
                f'and {handled} object{"" if handled == 1 else "s"} handled {since} ({self.rates["per_metre"]} % '
                f'per metre, {self.rates["per_handling"]} % per object)'), {
                    'level': level, 'low': low, 'low_below': low_at, 'driven_m': round(driven, 2),
                    'handled': handled, 'per_metre': self.rates['per_metre'],
                    'per_handling': self.rates['per_handling'], 'charged_before': self.charged}

    def charge(self, _p):
        """Drives to the charging station (standing pose `charger`), charges and sets the battery to 100 %."""
        _, drive = self.navigate({'to': 'charger'})
        before = self.level()
        wait = max(2.0, (100.0 - before) * float(self.rates.get('charge_time', 0.3)))
        time.sleep(wait)
        with self.battery_lock:
            self.battery_level = 100.0
            self.driven_since_charge, self.handled_since_charge, self.charged = 0.0, 0, True
        self.knowledge.set_robot(battery=100.0)
        return (f'drove to the charging station ({drive["time_s"]:.0f} s, {drive["driven_m"]:.1f} m; arrived with '
                f'{before:.0f} %) and charged to 100 % in {wait:.0f} s'), {
                    'level': 100.0, 'arrived_with': before, 'charge_s': round(wait, 1), 'pose': drive['pose']}

    def expiry(self, name):
        """Best-before date of a perishable item against today's date (scene.yaml facts): result fields
        and a phrase for the message (empty for items that do not go off)."""
        facts = self.scene['facts']
        best_before = facts.get('expiry', {}).get(name)
        if best_before is None:
            return {'perishable': False, 'expired': False}, ''
        today, best_before = date.fromisoformat(str(facts['today'])), date.fromisoformat(str(best_before))
        days = (best_before - today).days
        if days < 0:
            text = (f'; the {name} is past its best-before date: {best_before}, {days_text(-days)} before today '
                    f'({today})')
        else:
            text = f'; the {name} is good until {best_before} ({"today" if days == 0 else days_text(days) + " from today"})'
        return {'perishable': True, 'expired': days < 0, 'expiry': str(best_before), 'today': str(today)}, text

    def take_out(self, p):
        """Takes an object out of its storage (fridge, drawer) into the hand on its side."""
        name = p['object']
        if self.carrying:
            raise SkillError(f'the {SIDE_NAME[self.carrying["side"]]} hand already holds the '
                             f'{self.carrying["object"]}; the robot carries one object at a time')
        store, robot = self.at_storage(name, 'take out')
        if not self.in_storage(name):
            # It opens the storage and looks for the object, as an inspection does.
            look = float(self.scene.get('inspect_time', 3.0))
            time.sleep(look)
            seen = self.inspected.get(store['place'])
            if seen is None:
                before, was_there = f'{store["name"]} was not inspected before', None
            elif name in seen['present']:
                before, was_there = f'it was there at the inspection {time.time() - seen["time"]:.0f} s ago', True
            else:
                before, was_there = 'it was missing at the inspection too', False
            where = self.where_is(name)
            self.knowledge.gone(name, 'take_out')
            raise SkillError(f'{name} is not in {store["name"]}: the robot looked for {look:.0f} s and it is not '
                             f'there ({before}){f"; it is {where}" if where else ""}', 'item_gone', object=name,
                             place=store['place'], seen_at_inspection=was_there)
        side = self.scene.get('arm', 'l')
        wait = float(self.scene.get('storage_time', 10.0))
        time.sleep(wait)
        self.into_hand(name, side)
        level = self.use_battery()
        dates, dates_text = self.expiry(name)
        self.knowledge.taken_out(name, dates['expired'])
        return (f'took the {name} out of {store["name"]} into its {SIDE_NAME[side]} hand after standing in '
                f'front of it for {wait:.0f} s (the robot cannot open doors or drawers here; the {wait:.0f} s '
                f'stand for opening, taking out and closing){dates_text}'), {'arm': side, **dates, 'battery': level}

    def put_away(self, p):
        """Puts the carried object back into its storage (fridge, drawer)."""
        name = p['object']
        if not self.carrying or self.carrying['object'] != name:
            what = (f'the {self.carrying["object"]} in its {SIDE_NAME[self.carrying["side"]]} hand'
                    if self.carrying else 'nothing')
            raise SkillError(f'the robot is not carrying the {name} (it holds {what})')
        store, _ = self.at_storage(name, 'put away')
        x, y, z, yaw = self.scene['objects'][name]
        side = self.carrying['side']
        wait = float(self.scene.get('storage_time', 10.0))
        time.sleep(wait)
        self.pause(True)
        try:
            if not self.hand_joint(side, name, 'detach'):
                raise SkillError(f'the {SIDE_NAME[side]} hand did not let go of the {name} '
                                 f'(no confirmation from the simulator)')
            self.carrying = None
            self.set_pose(name, (x, y, z + 0.003), yaw)
        finally:
            self.pause(False)
        level = self.use_battery()
        self.wait_still(name)
        start = np.array([x, y, z]) + np.array(OBJECTS[name]['center'])
        off = np.linalg.norm(self.objects[name]['center'] - start)
        if off > 0.05 or self.objects[name]['up'] < 0.9:
            raise SkillError(f'the {name} did not stay in {store["name"]} ({off * 100:.0f} cm from its place)')
        return (f'put the {name} from its {SIDE_NAME[side]} hand back into {store["name"]} after standing in '
                f'front of it for {wait:.0f} s (opening, putting in and closing are not simulated)'), {'battery': level}

    def place(self, p):
        """Sets the carried object down upright at (x, y) on a surface, or at a named spot (`spot`:
        seat_a.main, seat_a.side, ..., seat_d.main, seat_d.side, middle[0..4] on the island, set_aside
        on the counter). The island spots of table_layout need not be within the 0.85 m reach (a
        simulation assumption, scene.yaml table_layout); every other goal must be."""
        name = p['object']
        spot = p.get('spot', p.get('at'))
        if spot is not None:
            spot = re.sub(r'\.(\d+)$', r'[\1]', str(spot))   # middle.0 -> middle[0]
            if spot not in self.spots:
                raise SkillError(f'unknown spot "{spot}" (known: {", ".join(self.spots)})')
            (gx, gy), surface = self.spots[spot]
        else:
            gx, gy, surface = float(p['x']), float(p['y']), p.get('surface', 'island')
        if not self.carrying or self.carrying['object'] != name:
            what = (f'the {self.carrying["object"]} in its {SIDE_NAME[self.carrying["side"]]} hand'
                    if self.carrying else 'nothing')
            raise SkillError(f'the robot is not carrying the {name} (it holds {what})')
        top = float(p['z_surface']) if 'z_surface' in p else self.scene['surfaces'][surface]
        goal = np.array([float(gx), float(gy), top])
        at = f'{spot} ({goal[0]:.2f}, {goal[1]:.2f})' if spot else f'({goal[0]:.2f}, {goal[1]:.2f})'
        # The island spots of table_layout (every named spot but set_aside, on the counter) are set from
        # the island's south end whatever their distance (scene.yaml table_layout: placement assumption).
        layout_spot = spot is not None and surface == 'island'
        distance = self.check_reach(goal, f'the goal {at} on the {surface}', self.robot_pose(fresh=True),
                                    limit=not layout_spot)
        # The goal spot must be free: no other object whose footprint would overlap.
        radius = max(OBJECTS[name]['size'][:2]) / 2
        for other, o in self.objects.items():
            if other == name:
                continue
            gap = math.dist(o['center'][:2], goal[:2]) - radius - max(OBJECTS[other]['size'][:2]) / 2
            on_surface = abs(o['center'][2] - (top + OBJECTS[other]['size'][2] / 2)) < 0.05
            if gap < 0.01 and on_surface:   # not one in a drawer below or in a hand
                raise SkillError(f'the goal spot on the {surface} is occupied: the {other} stands '
                                 f'{math.dist(o["center"][:2], goal[:2]) * 100:.0f} cm from it, the {name} '
                                 f'would touch it')
        side, yaw = self.carrying['side'], self.carrying['yaw']
        time.sleep(HANDOVER_DELAY)
        # Hand-off with the simulation paused: once the hand lets go, the object falls freely while the
        # pose change (~0.5 s) is under way, and a tall cereal box then arrived falling and spinning
        # and tipped over (tested). Paused, it is let go and moved without moving at all.
        self.pause(True)
        try:
            if not self.hand_joint(side, name, 'detach'):
                raise SkillError(f'the {SIDE_NAME[side]} hand did not let go of the {name} '
                                 f'(no confirmation from the simulator)')
            self.carrying = None
            self.set_pose(name, self.origin_for(name, goal[:2], top), yaw)
        finally:
            self.pause(False)
        if surface == 'island':
            self.knowledge.put_on_island(name, spot or [round(float(goal[0]), 3), round(float(goal[1]), 3)])
        else:
            self.knowledge.taken_from_island(name)
        level = self.use_battery()
        self.wait_still(name)
        obj = self.objects[name]
        error = math.dist(obj['center'][:2], goal[:2])
        if obj['up'] < 0.9:
            raise SkillError(f'the {name} fell over after it was set down on the {surface}')
        if abs(obj['center'][2] - (top + OBJECTS[name]['size'][2] / 2)) > 0.03:
            raise SkillError(f'the {name} is not standing on the {surface} after setting it down '
                             f'(height {obj["center"][2]:.2f} m)')
        beyond = (f' (beyond its {REACH:.2f} m reach: a table_layout spot, set under the placement assumption)'
                  if distance > REACH else '')
        return (f'set the {name} down from its {SIDE_NAME[side]} hand on the {surface} at {at}, {distance:.2f} m in '
                f'front of it{beyond}, {error * 100:.1f} cm from the target, standing upright'), {
                    'error_m': error, 'distance_m': distance, 'spot': spot, 'surface': surface,
                    'target': [float(goal[0]), float(goal[1])], 'reach_limit': not layout_spot,
                    'battery': level}

    def make_plan(self, p):
        """Plans setting the breakfast table (kitchen_planner.py) from what the robot knows now (inventory, the
        object in its hand, what is on the island, the places it has inspected, where it stands) and the
        request: `people` (1-4), `cereal` (how many of them want cereal; the others bread and cheese),
        `switches` and `declined` (the meals whose problem the people accepted, or declined, the other meal
        for), `assume_present` (true: as if every object were there, for the battery a whole run needs),
        `without` (['perishables_last']: plan without that condition), `compare_without` (the serving also
        planned without those conditions, to tell what they cost: `compared`). With `items` ({object: spot},
        the plan in force) it replans the rest instead: those items without the objects in `drop` and the items
        that depend on them (`dependents`), each keeping its spot. `purpose` (what the plan is for) is returned
        as it is. Saves the domain, problem and plan files of the call into `log_dir` (default: the folder of
        this start, plans_<time> in parameter log_dir)."""
        if 'people' not in p and p.get('items') is None:
            raise SkillError('make_plan needs `people` (how many, 1-4) or, to replan, `items`; optional: cereal, '
                             'switches, declined, assume_present, without, compare_without, drop, purpose, log_dir')
        snapshot = self.knowledge.snapshot()
        inventory = {o: entry['status'] for o, entry in snapshot['inventory'].items()}
        held = (self.carrying or {}).get('object')
        x, y, _ = self.robot_pose()
        replan = p.get('items') is not None
        try:
            if replan:
                plan = kitchen_planner.replan(self.scene, p['items'], p.get('drop', []), (x, y), sorted(self.inspected),
                                              held, snapshot['island'], p.get('without', []), self.domain)
            else:
                plan = kitchen_planner.make_plan(self.scene, p['people'], p.get('cereal', 0),
                                                 {} if p.get('assume_present') else inventory, p.get('switches', []),
                                                 (x, y), sorted(self.inspected), held, snapshot['island'],
                                                 p.get('without', []), self.domain, p.get('declined', []),
                                                 p.get('compare_without', []))
        except (ValueError, kitchen_planner.PlanningError) as e:
            raise SkillError(f'no plan: {e}') from None
        self.plan_calls += 1
        folder = p.get('log_dir') or self.plan_folder
        files = []
        for part in ('inspection', 'serving'):
            files += kitchen_planner.write_files(plan[part], folder, f'make_plan_{self.plan_calls:02d}_{part}',
                                                 self.domain)
        compared = plan.get('compared')
        if compared:
            files += kitchen_planner.write_files(
                compared['serving'], folder,
                f'make_plan_{self.plan_calls:02d}_serving_without_{"_and_".join(compared["without"])}', self.domain)
        names = {m: spec.get('name', m) for m, spec in self.scene['meals'].items()}
        purpose = f' ({p["purpose"]})' if p.get('purpose') else ''
        if replan:
            dropped = [self.scene['display_names'].get(o, o) for o in plan['dropped']]
            parts = [f'replanned the rest{purpose}: {len(plan["items"])} items'
                     + (f', without {", ".join(dropped)}' if dropped else '')
                     + (f' ({", ".join(plan["dependents"])} only with {", ".join(dict.fromkeys(plan["dependents"].values()))})'
                        if plan['dependents'] else '')]
        else:
            seats = '; '.join(f'{", ".join(s["seat"] for s in plan["seats"] if s["meal"] == m)}: {names[m]}'
                              for m in names if any(s['meal'] == m for s in plan['seats']))
            parts = [f'planned the table for {p["people"]}{purpose}'
                     + (' as if everything were there' if p.get('assume_present') else '')
                     + f' ({seats or "nobody can be served"})']
            for prob in plan['problems']:
                decided = ', switched' if prob['switched'] else ', declined' if prob['declined'] else ''
                check = (f' (not checked yet: {", ".join(prob["other_places"])})'
                         if prob['other_possible'] and prob['other_places'] else '')
                parts.append(f'{prob["meal"]} {"cannot be made" if prob["kind"] == "meal_missing" else "not for everyone"}'
                             f' ({", ".join(prob["missing"])} missing) for {", ".join(prob["people"])}; '
                             f'{prob["other_name"]} {"possible" if prob["other_possible"] else "not possible"} for '
                             f'them{check}{decided}')
            for item in plan['left_out']:
                parts.append(f'left out: {item["kind"]} ('
                             + (f'needs {item["requires"]})' if item['reason'] == 'requires' else 'missing)'))
        for part in ('inspection', 'serving'):
            r = plan[part]
            if r['engine']:
                parts.append(f'{part}: {len(r["actions"])} actions, {r["driving_m"]:.1f} m '
                             f'({r["engine"]}, {r["solve_time_s"]:.2f} s)')
        parts.append(f'conditions: {", ".join(plan["conditions"]) or "none"}; battery needed {plan["battery_needed"]} %')
        if compared:
            parts.append(f'without {" and ".join(compared["without"])}: {compared["cost"]} cm '
                         f'({plan["cost"] - compared["cost"]} cm less)')
        parts.append(f'files in {folder}')

        def summary(r):
            return {k: r[k] for k in ('cost', 'driving_m', 'handlings', 'engine', 'search', 'optimal', 'solve_time_s',
                                      'fallback_reason', 'conditions', 'battery_needed')} | {'actions': len(r['actions'])}

        result = {k: plan[k] for k in ('seats', 'problems', 'left_out', 'items', 'places', 'switches', 'declined',
                                       'dropped', 'dependents', 'actions', 'cost', 'driving_m', 'handlings', 'engine',
                                       'solve_time_s', 'conditions', 'battery_needed') if k in plan}
        result.update(inspection=summary(plan['inspection']), serving=summary(plan['serving']), files=files,
                      robot=[round(x, 3), round(y, 3)], inspected_before=sorted(self.inspected), replan=replan,
                      purpose=p.get('purpose', ''), meal_names=names)
        if compared:
            result['compared'] = {'without': compared['without'], 'cost': compared['cost'],
                                  'driving_m': compared['driving_m'], 'serving': summary(compared['serving']),
                                  'actions': [a['pddl'] for a in compared['serving']['actions']]}
        if not replan:
            result.update(people=int(p['people']), cereal=int(p.get('cereal', 0)),
                          assume_present=bool(p.get('assume_present')))
        return '; '.join(parts), result

    def object_pose(self, p):
        name = p['object']
        if name not in self.objects:
            raise SkillError(f'there is no {name} in the scene')
        c = self.objects[name]['center']
        msg = f'{name} is at ({c[0]:.2f}, {c[1]:.2f}, {c[2]:.2f})'
        if 'x' in p:
            d = math.dist(c[:2], (float(p['x']), float(p['y'])))
            ok = d <= float(p.get('tolerance', 0.05))
            msg += f', {d * 100:.1f} cm from ({float(p["x"]):.2f}, {float(p["y"]):.2f})'
            if not ok:
                raise SkillError(msg + f' - farther than the {float(p.get("tolerance", 0.05)) * 100:.0f} cm allowed')
        return msg, {'x': float(c[0]), 'y': float(c[1]), 'z': float(c[2])}


def main():
    rclpy.init()
    node = KitchenSkills()
    executor = MultiThreadedExecutor(num_threads=6)
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()

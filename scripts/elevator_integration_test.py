"""Robotsuz entegrasyon: gercek manager + gercek yurutucu, sahte Nav2/agv_recovery/TF/monitor/PLC.

Calistirma: source install/setup.bash; python3 -u elevator_integration_test.py (ROS_DOMAIN_ID=96, localhost).
Her GatePass sirasinda profil RECOVERY ve PLC pivot, aralarda NAV/normal olmali; ~90 s surer.
"""
import math, os, sys, tempfile, threading, time
from pathlib import Path

os.environ['ROS_DOMAIN_ID'] = '96'
os.environ['ROS_LOCALHOST_ONLY'] = '1'
sys.path.insert(0, '/home/agv/agv_ws/src/navigation/navigation/test/unit')

import rclpy  # noqa: E402
from test_map_bundle import make_editor_map, _elevator_points  # noqa: E402
from navigation.core.map_bundle import publish_bundle  # noqa: E402
from agv_nav_msgs.action import Recover  # noqa: E402
from agv_nav_msgs.msg import ManagerState, MonitorState  # noqa: E402
from agv_nav_msgs.srv import ElevatorCommand, SetMonitorProfile  # noqa: E402
from geometry_msgs.msg import Twist, TransformStamped  # noqa: E402
from nav2_msgs.action import ComputePathToPose, FollowPath  # noqa: E402
from nav2_msgs.srv import ClearEntireCostmap  # noqa: E402
from nav_msgs.msg import Odometry, Path as PathMsg  # noqa: E402
from rclpy.action import ActionServer  # noqa: E402
from rclpy.executors import MultiThreadedExecutor  # noqa: E402
from rclpy.node import Node  # noqa: E402
from rclpy.qos import DurabilityPolicy, QoSProfile  # noqa: E402
from sensor_msgs.msg import LaserScan  # noqa: E402
from std_msgs.msg import String  # noqa: E402
from tf2_ros import TransformBroadcaster  # noqa: E402

tmp = Path(tempfile.mkdtemp())
editor = make_editor_map(tmp, [], _elevator_points(), {})
publish_bundle(editor, 'kat0', '0', tmp / 'nav')
rclpy.init(args=['--ros-args', '-p', f'maps_root:={tmp / "nav"}', '-p', 'map_id:=kat0',
                 '-p', f'bag_dir:={tmp / "bags"}',
                 '-p', 'pose_file:=' + str(tmp / 'pose.yaml')])
from agv_manager.nodes.manager_node import ManagerNode  # noqa: E402
from agv_manager.nodes.elevator_executor import ElevatorExecutor  # noqa: E402

events = []
T0 = time.time()
def log(kind, *info):
    events.append((round(time.time() - T0, 2), kind, *info))


class World(Node):
    def __init__(self):
        super().__init__('fake_world')
        self.pose = [3.0, -2.0, math.pi / 2]
        self.profile = MonitorState.PROFILE_NAV
        self.plc = 'normal'
        self.gate_active_until = 0.0
        self.nav_active = False
        self.bc = TransformBroadcaster(self)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_timer(0.02, self.tick)
        self.create_timer(0.2, self.slow)
        self.scan_pub = self.create_publisher(LaserScan, '/scan', 10)
        self.odom_pub = self.create_publisher(Odometry, '/wheel_odom', 10)
        self.mon_pub = self.create_publisher(MonitorState, '/agv_collision_monitor/state', 10)
        self.plc_pub = self.create_publisher(String, '/plc/field_mode_state', latched)
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel_recovery', 10)
        self.create_subscription(String, '/plc/field_mode', self.on_plc, 10)
        self.create_subscription(Twist, '/cmd_vel_gate', self.on_gate, 10)
        self.create_subscription(Twist, '/cmd_vel_nav', lambda m: None, 10)
        self.create_service(SetMonitorProfile, '/agv_collision_monitor/set_profile', self.on_profile)
        self.create_service(ClearEntireCostmap, '/local_costmap/clear_entirely_local_costmap', self.on_clear)
        ActionServer(self, ComputePathToPose, 'compute_path_to_pose', self.plan)
        ActionServer(self, FollowPath, 'follow_path', self.follow)
        ActionServer(self, Recover, '/agv_recovery/recover', self.recover)
        self.angular = 0.0
        self.last = 0.0

    def on_plc(self, m):
        self.plc = m.data
        log('plc_req', m.data)
        self.plc_pub.publish(String(data=m.data))

    def on_gate(self, m):
        self.angular = m.angular.z
        self.last = time.time()
        if abs(m.linear.x) > 0 or abs(m.angular.z) > 0:
            self.gate_active_until = time.time() + 0.3
            if self.nav_active:
                log('OVERLAP gate while nav')

    def on_profile(self, req, res):
        self.profile = req.profile
        log('profile', req.profile)
        return res

    def on_clear(self, req, res):
        log('clear_local')
        return res

    def tick(self):
        if time.time() - self.last < 0.2:
            self.pose[2] += self.angular * 0.02
        t = TransformStamped()
        t.header.stamp = self.get_clock().now().to_msg()
        t.header.frame_id, t.child_frame_id = 'map', 'base_link'
        t.transform.translation.x, t.transform.translation.y = self.pose[:2]
        t.transform.rotation.z, t.transform.rotation.w = math.sin(self.pose[2] / 2), math.cos(self.pose[2] / 2)
        self.bc.sendTransform(t)
        o = Odometry()
        o.header.stamp = t.header.stamp
        o.twist.twist.angular.z = self.angular if time.time() - self.last < 0.2 else 0.0
        self.odom_pub.publish(o)
        s = LaserScan()
        s.header.stamp = t.header.stamp
        s.header.frame_id = 'laser_link'
        s.angle_min, s.angle_max, s.angle_increment = -2.35, 2.35, 0.0262
        s.range_min, s.range_max = 0.05, 30.0
        s.ranges = [3.0] * int(4.7 / 0.0262)
        self.scan_pub.publish(s)

    def slow(self):
        m = MonitorState()
        m.header.stamp = self.get_clock().now().to_msg()
        m.profile = self.profile
        self.mon_pub.publish(m)

    def plan(self, gh):
        g = gh.request
        res = ComputePathToPose.Result()
        res.path = PathMsg()
        res.path.header.frame_id = 'map'
        from geometry_msgs.msg import PoseStamped
        for x, y in ((self.pose[0], self.pose[1]), (g.goal.pose.position.x, g.goal.pose.position.y)):
            p = PoseStamped()
            p.header.frame_id = 'map'
            p.pose.position.x, p.pose.position.y = x, y
            p.pose.orientation.w = 1.0
            res.path.poses.append(p)
        gh.succeed()
        log('plan')
        return res

    def follow(self, gh):
        self.nav_active = True
        log('follow_start')
        end = gh.request.path.poses[-1].pose
        time.sleep(1.0)
        self.pose[0], self.pose[1] = end.position.x, end.position.y
        self.nav_active = False
        log('follow_end')
        gh.succeed()
        return FollowPath.Result()

    def recover(self, gh):
        g = gh.request
        log('gatepass', g.reason, round(g.gate_speed, 2), self.profile, self.plc)
        for _ in range(5):
            self.cmd_pub.publish(Twist())
            time.sleep(0.05)
        self.pose[0], self.pose[1] = g.gate_to.x, g.gate_to.y
        gh.succeed()
        r = Recover.Result()
        r.freed, r.message = True, 'tamam'
        return r


world = World()
manager = ManagerNode()
executor_node = ElevatorExecutor()
client = Node('integ_client')
cmd = client.create_client(ElevatorCommand, '/agv_manager/elevator')
states = []
def on_state(m):
    key = (ManagerState.__dict__.get('x'), m.mode, m.task_state, m.elevator_step, m.elevator_waiting_for)
    if not states or states[-1] != key:
        states.append(key)
        log('state', m.mode, m.task_state, m.elevator_step, m.elevator_waiting_for)
    states_last[0] = m
states_last = [None]
client.create_subscription(ManagerState, '/agv_manager/state', on_state,
                           QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
ex = MultiThreadedExecutor(num_threads=8)
for n in (world, manager, executor_node, client):
    ex.add_node(n)
threading.Thread(target=ex.spin, daemon=True).start()

ok = True
def check(name, cond, detail=''):
    global ok
    print(('PASS ' if cond else 'FAIL ') + name, detail)
    ok = ok and cond

def call(command, elevator='a1'):
    f = cmd.call_async(ElevatorCommand.Request(command=command, elevator_id=elevator))
    d = time.time() + 5
    while not f.done() and time.time() < d:
        time.sleep(0.05)
    return f.result()

def wait(pred, timeout=60):
    d = time.time() + timeout
    while time.time() < d:
        m = states_last[0]
        if m is not None and pred(m):
            return True
        time.sleep(0.1)
    return False

cmd.wait_for_service(timeout_sec=10)
time.sleep(3)
check('manager IDLE', states_last[0] is not None and states_last[0].mode == ManagerState.MODE_IDLE,
      states_last[0].mode if states_last[0] else None)

r = call('start', 'yok')
check('unknown elevator rejected', r is not None and not r.accepted, r.message if r else None)
r = call('confirm')
check('confirm rejected when nothing waits', r is not None and not r.accepted, r.message if r else None)

r = call('start')
check('start accepted', r is not None and r.accepted, r.message if r else None)
check('waits door_open', wait(lambda m: m.elevator_waiting_for == 'door_open'),
      states_last[0].message if states_last[0] else None)
check('mode ELEVATOR while waiting', states_last[0].mode == ManagerState.MODE_ELEVATOR)
check('task ELEVATOR_WAIT', states_last[0].task_state == ManagerState.TASK_ELEVATOR_WAIT)
passes = [e for e in events if e[1] == 'gatepass']
check('PLC pivot and RECOVERY profile during every GatePass',
      bool(passes) and all(e[4] == MonitorState.PROFILE_RECOVERY and e[5] == 'pivot' for e in passes),
      passes)
check('stage handed out while waiting (NAV, PLC normal)',
      world.profile == MonitorState.PROFILE_NAV and world.plc != 'pivot', (world.profile, world.plc))
check('robot at front', math.hypot(world.pose[0] - 1.0, world.pose[1] - 4.0) < 0.05, world.pose)

r = call('confirm')
check('confirm door_open', r is not None and r.accepted, r.message if r else None)
check('waits floor_ready', wait(lambda m: m.elevator_waiting_for == 'floor_ready'))
check('robot in cabin', math.hypot(world.pose[0] - 1.0, world.pose[1] - 5.2) < 0.05, world.pose)
r = call('confirm')
check('confirm floor_ready', r is not None and r.accepted)
check('session ends IDLE', wait(lambda m: m.mode == ManagerState.MODE_IDLE and not m.elevator_id, 90),
      states_last[0].message)
check('robot at door_out', math.hypot(world.pose[0] - 3.0, world.pose[1] - 0.0) < 0.05, world.pose)
check('profile back to NAV', world.profile == MonitorState.PROFILE_NAV)
check('PLC back to normal', world.plc != 'pivot', world.plc)
print('--- olaylar')
for e in events:
    print(e)
overlap = [e for e in events if e[1].startswith('OVERLAP')]
check('no gate/nav overlap', not overlap)

# Iptal denemesi
events.clear()
world.pose[:] = [3.0, -2.0, math.pi / 2]
call('start')
check('2nd start waits', wait(lambda m: m.elevator_waiting_for == 'door_open'))
r = call('cancel')
check('cancel accepted', r is not None and r.accepted)
check('cancel returns IDLE', wait(lambda m: m.mode == ManagerState.MODE_IDLE and not m.elevator_id, 15))
check('cancel hands out profile NAV', world.profile == MonitorState.PROFILE_NAV and world.plc != 'pivot',
      (world.profile, world.plc))

# Her yurutucu asamasi ayri ve kapatilmis (metadata.yaml yazilmis) bir bag birakmali.
executor_node.recorder.close()
bags = sorted(path.name for path in (tmp / 'bags').iterdir() if path.is_dir())
closed = [name for name in bags if (tmp / 'bags' / name / 'metadata.yaml').exists()]
check('one closed bag per stage', len(bags) >= 5 and closed == bags, (len(closed), bags))
sizes = [sum(f.stat().st_size for f in (tmp / 'bags' / name).glob('*.mcap')) for name in bags]
check('bags hold data', min(sizes[:4]) > 30000, sizes)

print('ALL OK' if ok else 'SOME FAILED')
os._exit(0 if ok else 1)

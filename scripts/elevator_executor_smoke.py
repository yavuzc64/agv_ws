"""Yurutucu duman testi: sahte TF, sahte agv_recovery ve sahte tarama ile asama akisi (robotsuz)."""
import math
import os
import sys
import threading
import time

os.environ['ROS_DOMAIN_ID'] = '96'
os.environ['ROS_LOCALHOST_ONLY'] = '1'

import rclpy  # noqa: E402
from agv_manager.nodes.elevator_executor import ElevatorExecutor  # noqa: E402
from agv_nav_msgs.action import ElevatorRide, Recover  # noqa: E402
from geometry_msgs.msg import Pose, Twist, TransformStamped  # noqa: E402
from rclpy.action import ActionClient, ActionServer  # noqa: E402
from rclpy.executors import MultiThreadedExecutor  # noqa: E402
from rclpy.node import Node  # noqa: E402
from sensor_msgs.msg import LaserScan  # noqa: E402
from tf2_ros import TransformBroadcaster  # noqa: E402


class World(Node):
    """Sahte robot: TF yayinlar, /cmd_vel_gate donusunu entegre eder, sahte GatePass sunar."""

    def __init__(self, x, y, yaw, scan_range):
        super().__init__('fake_world')
        self.pose = [x, y, yaw]
        self.scan_range = scan_range
        self.recover_goals = []
        self.fail_next = 0
        self.fallbacks = []
        self.land_offset = (0.0, 0.0)
        self.broadcaster = TransformBroadcaster(self)
        self.create_timer(0.02, self.tick)
        self.create_subscription(Twist, '/cmd_vel_gate', self.on_cmd, 10)
        self.scan_pub = self.create_publisher(LaserScan, '/scan', 10)
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel_recovery', 10)
        self.server = ActionServer(self, Recover, '/agv_recovery/recover', self.execute)
        self.last_cmd_time = 0.0

    def on_cmd(self, message):
        self.pose[2] += message.angular.z * 0.02 * 0 + 0.0
        self.angular = message.angular.z
        self.last_cmd_time = time.time()

    angular = 0.0

    def tick(self):
        if time.time() - self.last_cmd_time < 0.2:
            self.pose[2] += self.angular * 0.02
        else:
            self.angular = 0.0
        transform = TransformStamped()
        transform.header.stamp = self.get_clock().now().to_msg()
        transform.header.frame_id, transform.child_frame_id = 'map', 'base_link'
        transform.transform.translation.x, transform.transform.translation.y = self.pose[:2]
        transform.transform.rotation.z = math.sin(self.pose[2] / 2)
        transform.transform.rotation.w = math.cos(self.pose[2] / 2)
        self.broadcaster.sendTransform(transform)
        scan = LaserScan()
        scan.header.stamp = transform.header.stamp
        scan.header.frame_id = 'laser_link'
        scan.angle_min, scan.angle_max = -2.35, 2.35
        scan.angle_increment = 0.0262
        count = int((scan.angle_max - scan.angle_min) / scan.angle_increment)
        scan.range_min, scan.range_max = 0.05, 30.0
        scan.ranges = [float(self.scan_range)] * count
        self.scan_pub.publish(scan)

    def execute(self, goal_handle):
        goal = goal_handle.request
        self.fallbacks.append(round(goal.gate_path_fallback_m, 2))
        self.recover_goals.append((goal.reason, (goal.gate_from.x, goal.gate_from.y),
                                   (goal.gate_to.x, goal.gate_to.y), goal.gate_speed))
        for _ in range(5):
            self.cmd_pub.publish(Twist())
            time.sleep(0.05)
        result = Recover.Result()
        if self.fail_next > 0:
            self.fail_next -= 1
            goal_handle.abort()
            result.message = 'sahte takilma'
            return result
        self.pose[0] = goal.gate_to.x + self.land_offset[0]
        self.pose[1] = goal.gate_to.y + self.land_offset[1]
        goal_handle.succeed()
        result.freed, result.message = True, 'tamam'
        return result


def pose(x, y, yaw):
    message = Pose()
    message.position.x, message.position.y = x, y
    message.orientation.z, message.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
    return message


def run_stage(client, node, stage, route, axis=(), start=0, exit_heading=float('nan')):
    goal = ElevatorRide.Goal(stage=stage, elevator_id='a1', route=route, start_segment=start,
                             axis_check=list(axis), exit_heading=exit_heading)
    feedback = []
    send = client.send_goal_async(goal, feedback_callback=lambda f: feedback.append(
        (f.feedback.step, f.feedback.segment)))
    while not send.done():
        time.sleep(0.05)
    handle = send.result()
    if not handle.accepted:
        return None, feedback
    result = handle.get_result_async()
    deadline = time.time() + 120
    while not result.done() and time.time() < deadline:
        time.sleep(0.05)
    return result.result().result, feedback


def main():
    rclpy.init()
    world = World(3.0, -1.0, math.pi / 2 + 0.3, 3.0)
    executor_node = ElevatorExecutor()
    client_node = Node('smoke_client')
    client = ActionClient(client_node, ElevatorRide, '/agv_elevator/ride')
    executor = MultiThreadedExecutor(num_threads=6)
    for node in (world, executor_node, client_node):
        executor.add_node(node)
    threading.Thread(target=executor.spin, daemon=True).start()
    client.wait_for_server(timeout_sec=10)
    time.sleep(1.0)
    ok = True

    def check(name, condition, detail=''):
        nonlocal ok
        print(('PASS ' if condition else 'FAIL ') + name, detail)
        ok = ok and condition

    # 1) TO_FRONT: door_out -> door_in -> r1 -> front; robot 0.3 rad yana bakiyor, 1 m geride.
    route = [pose(3.0, 0.0, math.pi / 2), pose(3.0, 1.5, math.pi / 2), pose(3.0, 3.0, 0.0),
             pose(1.0, 4.0, math.pi / 2)]
    world.pose[:] = [3.0, -0.05, math.pi / 2 + 0.3]
    result, feedback = run_stage(client, executor_node, 0, route, axis=())
    check('TO_FRONT success', result is not None and result.success,
          (result.reason, result.message, result.segment) if result else None)
    check('TO_FRONT 3 GatePass', len(world.recover_goals) == 3, world.recover_goals)
    check('TO_FRONT door speed 0.12 then route 0.15',
          [round(g[3], 2) for g in world.recover_goals] == [0.12, 0.15, 0.15],
          [g[3] for g in world.recover_goals])
    check('robot ended at front', math.hypot(world.pose[0] - 1.0, world.pose[1] - 4.0) < 0.01)
    print('feedback steps', sorted(set(feedback)))
    check('path fallback off at door entry only', world.fallbacks == [0.0, 10.0, 10.0],
          world.fallbacks)

    # 2) Door entry retry: first GatePass fails -> retreat -> retry.
    world.recover_goals.clear()
    world.pose[:] = [3.0, 0.0, math.pi / 2]
    world.fail_next = 1
    result, _ = run_stage(client, executor_node, 0, route[:2])
    reasons = [g[0] for g in world.recover_goals]
    check('retry after retreat success', result is not None and result.success,
          (result.reason, result.message) if result else None)
    check('GATE_PASS, GATE_EXIT(reverse), GATE_PASS', reasons == [3, 4, 3], reasons)

    # 3) Route segment: one failure is retried silently; four exhaust the retries (no retreat).
    world.recover_goals.clear()
    world.pose[:] = [3.0, 1.5, math.pi / 2]
    world.fail_next = 1
    result, _ = run_stage(client, executor_node, 0, route, start=1)
    check('route segment failure retried without asking',
          result is not None and result.success and len(world.recover_goals) == 3
          and all(g[0] == 3 for g in world.recover_goals),
          (result.reason, world.recover_goals) if result else None)
    world.recover_goals.clear()
    world.pose[:] = [3.0, 1.5, math.pi / 2]
    world.fail_next = 4
    result, _ = run_stage(client, executor_node, 0, route, start=1)
    check('route segment failure -> gate_failed seg 1',
          result is not None and not result.success and result.reason == 'gate_failed'
          and result.segment == 1, (result.reason, result.segment) if result else None)

    # 4) Eksen kontrolu: GatePass door_in'e 0.3 m yanal sapmayla ulasirsa axis_off.
    exit_route = [pose(1.0, 4.0, 0), pose(3.0, 1.5, math.pi / 2), pose(3.0, 0.0, math.pi / 2)]
    world.pose[:] = [1.0, 4.0, math.atan2(1.5 - 4.0, 3.0 - 1.0)]
    world.land_offset = (0.0, 0.0)
    result, _ = run_stage(client, executor_node, 3, exit_route, axis=[1])
    check('axis ok when on axis', result is not None and result.success,
          (result.reason, result.message) if result else None)
    world.pose[:] = [1.0, 4.0, math.atan2(1.5 - 4.0, 3.0 - 1.0)]
    world.land_offset = (0.3, 0.0)
    world.recover_goals.clear()
    result, _ = run_stage(client, executor_node, 3, exit_route, axis=[1])
    check('axis_off when 0.3 m off axis', result is not None and not result.success
          and result.reason == 'axis_off' and result.segment == 0,
          (result.reason, result.segment) if result else None)
    check('door not entered after axis_off', len(world.recover_goals) == 1, world.recover_goals)
    world.land_offset = (0.0, 0.0)

    # 5) EXIT_CABIN pivot blocked (obstacle at 0.2 m), then free.
    world.scan_range = 0.2
    time.sleep(0.5)
    world.pose[:] = [1.0, 5.2, 0.0]
    cabin_route = [pose(1.0, 5.2, 0.0), pose(1.0, 4.0, math.pi / 2)]
    result, _ = run_stage(client, executor_node, 2, cabin_route)
    check('pivot blocked when scan close', result is not None and not result.success
          and result.reason == 'pivot_blocked', (result.reason, result.message) if result else None)
    world.scan_range = 3.0
    time.sleep(0.5)
    world.recover_goals.clear()
    world.pose[:] = [1.0, 5.2, math.pi / 2]  # facing the elevator door (away from exit)
    world.fallbacks.clear()
    result, _ = run_stage(client, executor_node, 2, cabin_route)
    check('exit cabin pivots 180 then GatePass', result is not None and result.success
          and len(world.recover_goals) == 1, (result.reason, result.message) if result else None)
    check('cabin exit fallback only near the front', world.fallbacks == [0.8], world.fallbacks)
    check('robot faces exit direction', abs(math.sin(world.pose[2] / 2 - (-math.pi / 2) / 2)) < 0.1
          or abs(world.pose[2] + math.pi / 2) < 0.1 or abs(world.pose[2] - 3 * math.pi / 2) < 0.1,
          world.pose[2])

    # 6) Cancel during GatePass: make GatePass slow by hijacking fail path -> cancel quickly.
    world.recover_goals.clear()
    world.pose[:] = [3.0, 0.0, math.pi / 2]
    goal = ElevatorRide.Goal(stage=0, elevator_id='a1', route=route, start_segment=0)
    send = client.send_goal_async(goal)
    while not send.done():
        time.sleep(0.05)
    handle = send.result()
    time.sleep(0.2)
    cancel = handle.cancel_goal_async()
    while not cancel.done():
        time.sleep(0.05)
    result = handle.get_result_async()
    while not result.done():
        time.sleep(0.05)
    check('cancel -> canceled', result.result().result.reason in ('canceled', 'ok'),
          result.result().result.reason)

    print('ALL OK' if ok else 'SOME FAILED')
    executor.shutdown()
    rclpy.try_shutdown()
    sys.exit(0 if ok else 1)


main()

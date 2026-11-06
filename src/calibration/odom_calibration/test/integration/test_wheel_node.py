# Copyright 2026 agv
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

"""WheelCalibrationNode, sahte robotun bildigi gercek harekete karsi (donanim yok)."""

import math
import os
import threading
import time
from typing import Iterator

from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from odom_calibration.calib_math import wrap_angle
from odom_calibration.fake_robot import FakeRobot
from odom_calibration.wheel_node import WheelCalibrationNode
import pytest
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter


class Rig:
    """Testin kurdugu sahte robot ve kalibrasyon dugumu icin duz bir tutucu."""


@pytest.fixture()
def rig() -> Iterator[Rig]:
    """Gercek yaricaplari/izi nominalden farkli bir sahte robot ve kalibrasyon dugumu kurar."""
    os.environ['ROS_LOCALHOST_ONLY'] = '1'
    os.environ['ROS_DOMAIN_ID'] = '92'
    rclpy.init(args=['--ros-args', '-p', 'true_radius_left:=0.098',
                     '-p', 'true_radius_right:=0.099', '-p', 'true_track:=0.55'])
    r = Rig()
    r.robot = FakeRobot()
    r.node = WheelCalibrationNode()
    r.driver = Node('test_driver')
    r.pub = r.driver.create_publisher(Twist, 'cmd_vel', 10)
    r.out = []
    r.driver.create_subscription(Odometry, 'calibration/wheel/odom', r.out.append, 50)
    ex = SingleThreadedExecutor()
    for n in (r.robot, r.node, r.driver):
        ex.add_node(n)
    th = threading.Thread(target=ex.spin, daemon=True)
    th.start()
    yield r
    ex.shutdown()
    for n in (r.robot, r.node, r.driver):
        n.destroy_node()
    rclpy.shutdown()
    th.join(timeout=2)


def drive(rig: Rig, v: float, w: float, seconds: float) -> None:
    """20 Hz komut yayinlar, sonra robotun tamamen durmasini bekler."""
    msg = Twist()
    msg.linear.x, msg.angular.z = v, w
    end = time.monotonic() + seconds
    while time.monotonic() < end:
        rig.pub.publish(msg)
        time.sleep(0.05)
    time.sleep(1.5)


def pose(rig: Rig) -> tuple:
    """Dugumun entegratorundaki son (x, y, yaw) degerini verir."""
    it = rig.node.integrator
    return it.x, it.y, it.yaw


def test_candidate_geometry_reproduces_the_true_motion(rig: Rig) -> None:
    """Gercek yaricaplar ve iz verilince poz, sahte robotun gercek hareketiyle ortusur."""
    rig.node.set_parameters([Parameter('wheel_radius_left', value=0.098),
                             Parameter('wheel_radius_right', value=0.099),
                             Parameter('track_width', value=0.55)])
    drive(rig, 0.2, 0.3, 4.0)
    x, y, yaw = pose(rig)
    assert math.hypot(rig.robot.true_x, rig.robot.true_y) > 0.5
    assert x == pytest.approx(rig.robot.true_x, abs=0.01)
    assert y == pytest.approx(rig.robot.true_y, abs=0.01)
    assert wrap_angle(yaw - rig.robot.true_yaw) == pytest.approx(0.0, abs=0.01)
    assert rig.out and rig.out[-1].header.frame_id == 'odom'


def test_nominal_geometry_reproduces_the_driver_odometry(rig: Rig) -> None:
    """Nominal geometride poz, surucunun kendi (nominal) odometrisiyle ortusur."""
    # Dugumun varsayilani robot.yaml'dan gelir ve kalibrasyonla degisir; sahte robotun
    # nominali acikca verilir ki test robot.yaml'a bagli kalmasin.
    rig.node.set_parameters([Parameter('wheel_radius_left', value=rig.robot.r),
                             Parameter('wheel_radius_right', value=rig.robot.r),
                             Parameter('track_width', value=rig.robot.b)])
    drive(rig, 0.2, 0.3, 4.0)
    x, y, yaw = pose(rig)
    assert math.hypot(rig.robot.od_x, rig.robot.od_y) > 0.5
    assert x == pytest.approx(rig.robot.od_x, abs=0.01)
    assert y == pytest.approx(rig.robot.od_y, abs=0.01)
    assert wrap_angle(yaw - rig.robot.od_yaw) == pytest.approx(0.0, abs=0.01)


def test_wrong_geometry_is_visibly_off_and_reset_clears_it(rig: Rig) -> None:
    """Yanlis aday geometri gercekten uzaklasir; sifirlama pozu siler."""
    drive(rig, 0.2, 0.3, 4.0)
    assert abs(wrap_angle(rig.node.integrator.yaw - rig.robot.true_yaw)) > 0.01
    rig.node.integrator.reset()
    assert pose(rig) == (0.0, 0.0, 0.0)


def test_invalid_geometry_is_rejected(rig: Rig) -> None:
    """Sifir ya da negatif yaricap reddedilir ve mevcut deger korunur."""
    before = rig.node.integrator.radius_left
    result = rig.node.set_parameters([Parameter('wheel_radius_left', value=-0.1)])
    assert not result[0].successful
    assert rig.node.integrator.radius_left == before

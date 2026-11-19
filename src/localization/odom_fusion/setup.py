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

"""odom_fusion paketinin kurulum betigi (ament_python)."""

from setuptools import find_packages, setup

package_name = 'odom_fusion'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='agv',
    maintainer_email='yavuzcengiz.9304@gmail.com',
    description='Wheel odometry and D455 gyro fusion helpers for the AGV EKF.',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'imu_preprocess = odom_fusion.imu_preprocess:main',
            'slip_gate = odom_fusion.slip_gate:main',
            'standstill_guard = odom_fusion.standstill_guard:main',
        ],
    },
)

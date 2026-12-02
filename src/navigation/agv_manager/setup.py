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

"""agv_manager paketinin kurulum betigi (ament_python)."""

from setuptools import find_packages, setup

package_name = 'agv_manager'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/config',
         ['config/manager.yaml', 'config/elevator_scenario.yaml', 'config/elevator.yaml']),
        ('share/' + package_name + '/launch',
         ['launch/elevator_scenario.launch.py', 'launch/elevator.launch.py']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='agv',
    maintainer_email='yavuzcengiz.9304@gmail.com',
    description='Process supervision, navigation tasks, system mode and peripherals of the AGV.',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'agv_manager = agv_manager.nodes.manager_node:main',
            'elevator_scenario = agv_manager.nodes.elevator_scenario:main',
            'elevator_executor = agv_manager.nodes.elevator_executor:main',
        ],
    },
)

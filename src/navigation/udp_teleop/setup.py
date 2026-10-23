from setuptools import find_packages, setup

package_name = "udp_teleop"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="agv",
    maintainer_email="yavuzcengiz.9304@gmail.com",
    description="Manual driving of the AGV from another computer over signed UDP packets.",
    license="Apache-2.0",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            "udp_teleop_node = udp_teleop.udp_teleop_node:main",
        ],
    },
)

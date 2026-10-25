from setuptools import find_packages, setup

package_name = "odom_calibration"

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
    description="Odometry-feedback ground test runner and calibration helpers for the AGV.",
    license="Apache-2.0",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            "odom_calibration = odom_calibration.cli:main",
            "fake_robot = odom_calibration.fake_robot:main",
        ],
    },
)

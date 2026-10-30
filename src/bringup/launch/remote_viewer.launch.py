"""Laptop tarafi: yalnizca RViz acar; robot modeli ve sensor verisi agdan gelir.

Surucu, sensor veya robot_state_publisher baslatmaz. Baslarken ROS_DOMAIN_ID ve
ROS_STATIC_PEERS ortam degiskenlerini denetler, acilistan sonra robotun topic'leri gorunmuyorsa
olasi nedeni yazar. Hicbir deger kodda sabit degildir, hepsi ortamdan okunur.

    export ROS_DOMAIN_ID=42
    export ROS_STATIC_PEERS=<robotun IP'si>
    ros2 launch bringup remote_viewer.launch.py
"""
import os
import subprocess

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, TimerAction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import launch.logging

CHECK_DELAY_S = 10.0       # RViz acildiktan sonra topic denetimine kadar bekleme [s]
REQUIRED_TOPICS = ("/tf", "/robot_description")


def _check_environment(context, *args, **kwargs):
    """Domain ve kesif ayarini denetler; eksikse uyari basar."""
    logger = launch.logging.get_logger("remote_viewer")
    domain = os.environ.get("ROS_DOMAIN_ID")
    if not domain:
        logger.warning(
            "ROS_DOMAIN_ID ayarli degil, 0 kullanilacak. Robot farkli bir domain'deyse "
            "robottaki degeri verin: export ROS_DOMAIN_ID=<deger>"
        )
    else:
        logger.info("ROS_DOMAIN_ID=%s (robottakiyle ayni olmali)" % domain)
    if not os.environ.get("ROS_STATIC_PEERS"):
        logger.warning(
            "ROS_STATIC_PEERS ayarli degil. Laptop Wi-Fi'da, robot kabloda ise multicast "
            "gecmeyebilir ve robot gorunmez. export ROS_STATIC_PEERS=<robotun IP'si>"
        )
    else:
        logger.info("ROS_STATIC_PEERS=%s" % os.environ["ROS_STATIC_PEERS"])
    return []


def _check_topics(context, *args, **kwargs):
    """Robotun topic'leri gorunuyor mu bakar; gorunmuyorsa olasi nedeni yazar."""
    logger = launch.logging.get_logger("remote_viewer")
    # --no-daemon: eski ortamla baslamis bir daemon yanlis sonuc vermesin.
    try:
        result = subprocess.run(
            ["ros2", "topic", "list", "--no-daemon"],
            capture_output=True, text=True, timeout=20, check=False,
        )
    except (OSError, subprocess.TimeoutExpired) as error:
        logger.warning("Topic listesi alinamadi: %s" % error)
        return []
    visible = set(result.stdout.split())
    missing = [topic for topic in REQUIRED_TOPICS if topic not in visible]
    if missing:
        logger.warning(
            "Robotun topic'leri gorunmuyor (%s). Kontrol: robotta full_stack calisiyor mu, "
            "ROS_DOMAIN_ID robotla ayni mi, ROS_STATIC_PEERS robotun IP'sini gosteriyor mu, "
            "ag baglantisi var mi (ping)." % ", ".join(missing)
        )
    else:
        logger.info("Robotun topic'leri gorunuyor.")
    return []


def generate_launch_description() -> LaunchDescription:
    """RViz'i ve baslangic denetimlerini kurar.

    Returns:
        Launch tanimi.
    """
    rviz_config = os.path.join(get_package_share_directory("bringup"), "rviz", "remote.rviz")
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "fixed_frame", default_value="odom", description="RViz sabit cercevesi"
            ),
            DeclareLaunchArgument(
                "rviz_config", default_value=rviz_config, description="RViz ayar dosyasi"
            ),
            OpaqueFunction(function=_check_environment),
            Node(
                package="rviz2",
                executable="rviz2",
                arguments=[
                    "-d", LaunchConfiguration("rviz_config"),
                    "-f", LaunchConfiguration("fixed_frame"),
                ],
                output="screen",
            ),
            TimerAction(period=CHECK_DELAY_S, actions=[OpaqueFunction(function=_check_topics)]),
        ]
    )

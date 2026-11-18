"""Laptop tarafi: yalnizca RViz acar; robot modeli ve sensor verisi agdan gelir.

Surucu, sensor veya robot_state_publisher baslatmaz. Baslarken ROS_DOMAIN_ID ve
ROS_STATIC_PEERS ortam degiskenlerini denetler, acilistan sonra robotun topic'leri gorunmuyorsa
olasi nedeni yazar. Hicbir deger kodda sabit degildir, hepsi ortamdan okunur.

view:=full (varsayilan) sensorlerle tam gorunum, view:=mapping yalnizca TF + robot modeli + /map
(sabit cerceve map). RViz yalnizca acik ekranlarin topic'lerine abone olur; abone olunmayan
sensor verisi aga hic cikmaz. Robot meshi package://description/... ile laptopun kendi diskinden
yuklenir, bu yuzden laptopta description paketi derli ve source edilmis olmalidir.

    export ROS_DOMAIN_ID=42
    export ROS_STATIC_PEERS=<robotun IP'si>
    ros2 launch bringup remote_viewer.launch.py
    ros2 launch bringup remote_viewer.launch.py view:=mapping
    ros2 launch bringup remote_viewer.launch.py view:=nav2   # navigation.launch.py: harita, costmap, plan, AMCL
    ros2 launch bringup remote_viewer.launch.py view:=kayit  # rota_kaydi.launch.py: harita + 2D Pose Estimate
    ros2 launch bringup remote_viewer.launch.py view:=customnav  # autonomy.launch.py: Nav2 + monitor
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
# Gorunum adi: (RViz ayar dosyasi, varsayilan sabit cerceve, gorunmesi beklenen topic'ler).
VIEWS = {
    "full": ("remote.rviz", "odom", ("/tf", "/robot_description")),
    "mapping": ("mapping_remote.rviz", "map", ("/tf", "/robot_description", "/map")),
    "nav2": ("nav2_remote.rviz", "map", ("/tf", "/robot_description", "/map", "/scan")),
    "kayit": ("kayit_remote.rviz", "map", ("/map",)),
    "customnav": ("customnav_remote.rviz", "map",
                  ("/tf", "/robot_description", "/map", "/scan", "/agv_manager/state")),
}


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


def _check_topics(context, required_topics=(), *args, **kwargs):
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
    missing = [topic for topic in required_topics if topic not in visible]
    if missing:
        logger.warning(
            "Robotun topic'leri gorunmuyor (%s). Kontrol: robotta full_stack (haritalamada "
            "localization slam:=true) calisiyor mu, "
            "ROS_DOMAIN_ID robotla ayni mi, ROS_STATIC_PEERS robotun IP'sini gosteriyor mu, "
            "ag baglantisi var mi (ping)." % ", ".join(missing)
        )
    else:
        logger.info("Robotun topic'leri gorunuyor.")
    return []


def _start_viewer(context, *args, **kwargs):
    """Secilen gorunume gore RViz'i ve gecikmeli topic denetimini kurar."""
    view = LaunchConfiguration("view").perform(context)
    if view not in VIEWS:
        raise RuntimeError("view %r bilinmiyor; secenekler: %s" % (view, ", ".join(VIEWS)))
    config_name, default_frame, required_topics = VIEWS[view]
    rviz_config = LaunchConfiguration("rviz_config").perform(context) or os.path.join(
        get_package_share_directory("bringup"), "rviz", config_name
    )
    fixed_frame = LaunchConfiguration("fixed_frame").perform(context) or default_frame
    return [
        Node(
            package="rviz2",
            executable="rviz2",
            arguments=["-d", rviz_config, "-f", fixed_frame],
            output="screen",
        ),
        TimerAction(
            period=CHECK_DELAY_S,
            actions=[
                OpaqueFunction(
                    function=_check_topics, kwargs={"required_topics": required_topics}
                )
            ],
        ),
    ]


def generate_launch_description() -> LaunchDescription:
    """RViz'i ve baslangic denetimlerini kurar.

    Returns:
        Launch tanimi.
    """
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "view", default_value="full", description="Gorunum: full, mapping, nav2, kayit veya customnav"
            ),
            DeclareLaunchArgument(
                "fixed_frame",
                default_value="",
                description="RViz sabit cercevesi; bos ise gorunumunki (full: odom, mapping: map)",
            ),
            DeclareLaunchArgument(
                "rviz_config",
                default_value="",
                description="RViz ayar dosyasi; bos ise gorunumunki",
            ),
            OpaqueFunction(function=_check_environment),
            OpaqueFunction(function=_start_viewer),
        ]
    )

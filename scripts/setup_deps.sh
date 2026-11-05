#!/usr/bin/env bash
# Host apt on kosullari (ENVIRONMENT_RULES.md). sudo ister; kullanici kendi terminalinde calistirir.
# ROS paketleri birlikte yukseltilir: karisik sync ABI sorunu cikarabilir.
set -euo pipefail

cd "$(dirname "$0")/.."

sudo apt update
apt list --upgradable 2>/dev/null | grep ros-jazzy || true
sudo apt install --only-upgrade 'ros-jazzy-*'
# navigation2 + nav2-bringup: harita kaydi (nav2_map_server) ve ilerideki otonom surus.
# nav2-bringup Gazebo ve TB3/TB4 simulasyonlarini da getirir.
sudo apt install ros-jazzy-navigation2 ros-jazzy-nav2-bringup ros-jazzy-laser-filters python3-matplotlib
rosdep install --from-paths src --ignore-src -r -y

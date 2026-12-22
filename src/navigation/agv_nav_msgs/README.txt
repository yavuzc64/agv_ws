agv_nav_msgs

BLUF: Navigasyon düğümlerinin paylaştığı özel mesaj, servis ve action tanımları; kod içermez.
Arayüz sözleşmesinin parçasıdır (navigation/docs/ARAYUZ.md). Alan eklemek kullanan herkesi etkiler:
önce ARAYUZ.md'yi güncelle.

HIZLI BAŞLANGIÇ
  colcon build --symlink-install --packages-select agv_nav_msgs
  ros2 interface show agv_nav_msgs/msg/MonitorState

ARAYÜZ
  msg/MonitorState.msg          agv_collision_monitor -> agv_manager, agv_recovery
  msg/MotionHealth.msg          agv_motion_health -> agv_manager, agv_recovery
  msg/PlannerDebug.msg          agv_local_planner -> RViz/izleme
  msg/ManagerState.msg          agv_manager -> izleme, operatör (mod, görev, süreç grupları)
  srv/SetMonitorProfile.srv     agv_manager -> agv_collision_monitor (nav / recovery)
  action/Recover.action         agv_manager -> agv_recovery

KISITLAR
  agv_ öneki CONVENTIONS §1.1'e bilinçli istisnadır (DECISION_LOG K21, K22).

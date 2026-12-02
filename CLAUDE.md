# AGV workspace (ROS 2 Jazzy, Ubuntu 24.04)

## Read before acting
- Creating files, packages or directories, or adding dependencies: read `ENVIRONMENT_RULES.md` first.
- Editing or writing code, tests or READMEs: read `CONVENTIONS.md` first.
- Hardware and other technical details: @docs/hardware.md (router to the sensor package README.txt files). Never guess a hardware value; make it a parameter and ask.
- Past decisions and open items: `docs/DECISION_LOG.md`.
- If rules conflict or cannot be applied, stop and ask.

## Working rules
- Commit only when the user says so. English messages, no Co-Authored-By trailer.
- Never run motors or touch real hardware without asking first; state speeds, duration and e-stop readiness.
- Warn before starting work expected to take more than 15 minutes.
- No `sudo` (give the command to the user), no `pkill -f`.
- ROS domain: real robot sessions use `ROS_DOMAIN_ID=42`; automated tests use 92 (odom_calibration), 91 (udp_teleop), 95 (map_editor) and 96 (elevator, `scripts/elevator_*.py`) on localhost so they never meet the real driver.
- Chat and docs in Turkish; code, comments' identifiers and commit messages follow CONVENTIONS.md.

## Current state
- Navigation (branch `CustomNav`, decisions K21, K22): design `docs/CustomNav/local_planner_design.md`; Twist cmd_vel chain, no BT, D455 used only as IMU. The agent writes all packages: C++ `agv_nav_core`, `agv_local_planner`, `agv_collision_monitor`, `agv_motion_health`, `agv_recovery`; Python `agv_manager` (single decision point: process groups, task, modes, lights/siren); `navigation` (Nav2 config + launch), `agv_nav_msgs`. Start: `ros2 launch bringup autonomy.launch.py`. Interface contract: `src/navigation/navigation/docs/ARAYUZ.md`. Plan v3, phases and open questions: `docs/CustomNav/PLAN.md` (v2: `archive/customnav_v2/`); field tests: `docs/CustomNav/SAHA_TESTLERI.md`. Driven autonomously on the real robot at 0.40 m/s in a safe area; obstacle detour (phase 8) not implemented, stuck recovery written but disabled (`stuck_action_enabled: false`). Robot base data: `docs/NAVIGASYON_TEMEL_VERILER.md`. Old plans: `archive/nav2_archive/` (invalid).
- Elevator (branch `Asansor`, decision K27): `agv_manager` runs the task (`core/elevator_task.py`, `nodes/elevator_client.py`); executor action `/agv_elevator/ride` (`nodes/elevator_executor.py`) is driven only by the manager; points come from `elevators.yaml` in the map package (editor `properties.elevator/role/order`); confirmations from the console "Asansör" panel (`/agv_manager/elevator`). Tested robotless only; not tried on the robot (field plan: place elevator points in the editor, publish, staged motor tests). Old `elevator_scenario` stays until then (K26).
- `odom_calibration`, `odom_fusion` conform to CONVENTIONS.md; `udp_teleop` and `roboteq_driver` do not yet (do not touch unless asked).
- EKF (wheel + D455 gyro, `localization` + `odom_fusion`) runs offline and standing still only; not yet validated while driving (field plan: `src/localization/odom_fusion/docs/SAHA_KOSUSU.md`). `slip_gate` (adaptive:=true) is off by default and tested on synthetic slip only. Lesson: `docs/EKF_ile_Odom_dersi.html`.
- Map editor (decision K20): `src/web/map_editor`, browser UI served by a ROS 2 node (`ros2 launch map_editor map_editor.launch.py`, port 8080). Phase 1 done (drawing tools, revisions under `maps/<map_id>/`, activation writes the Nav2 `map.yaml`); zones done; Analysis mode (filters F2-F5, reachability/safety report, `edits.json`, decision K21) done in the browser; K22 (2026-11-16): multiple open maps with tabs, overlay/diff and floor alignment (`maps/map_editor/config/alignments.yaml`, never written into maps), select-and-transform, measuring, canvas crop/expand; K23 (2026-11-20): right-drag rotation in the reference-align tool and a named goal/via waypoint list (`waypoints.yaml` per revision, PoseStamped layout, `docs/KULLANIM_NOKTALAR.md`); all editor files live under `maps/map_editor/` (Nav2 will read `maps/map_editor/maps/<id>/map.yaml`, navigation side not adapted yet). Not yet tried on the robot; live Nav2 reload is still open.
- Unknown (ask when needed): remaining OLCULECEK entries in `src/description/config/robot.yaml`. Lidar yaw/pitch and camera yaw are 0 (user, 2026-11-10); camera pitch +1 deg. Hokuyo IP is in `hokuyo.yaml`, RealSense serial_no (146222250066) in `realsense.yaml`; `urg_node` connects and streams from the UAM-05LP-T301, data quality not yet measured.

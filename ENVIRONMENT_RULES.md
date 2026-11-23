# AGV Workspace Environment & Dependency Governance Rules

This document defines the strict filesystem layout, dependency installation protocols, and portability constraints for the AGV project running on **Ubuntu 24.04 (Noble Numbat)** and **ROS 2 Jazzy Jalisco** on Cincoze industrial hardware (DI-1000 series).

> **CRITICAL DIRECTIVE FOR AI AGENTS:**
> Never install libraries or modify global directories arbitrarily. Do NOT execute global `sudo pip install` or place raw headers/binaries into `/usr/local` or `/usr/lib`. Always follow the precedence hierarchy below.

---

## 1. Directory Structure Specifications

All operations must strictly respect this directory layout:

```text
/home/<user>/
├── .venv/                         # Isolated Python virtual environments
│   └── agv_env/                   # System-site-packages enabled venv
├── agv_ws/                        # Core ROS 2 Workspace
│   ├── CLAUDE.md                  # Agent entry point (the only .md files at the root,
│   ├── CONVENTIONS.md             #  together with the two rule files)
│   ├── ENVIRONMENT_RULES.md
│   ├── src/                       # Colcon source packages only (no loose docs)
│   │   ├── bringup/               # System launch files, high-level configs
│   │   ├── description/           # URDF/xacro, sensor mounting poses (static TF)
│   │   ├── navigation/            # Nav2 configurations and nodes (e.g. udp_teleop)
│   │   ├── localization/          # EKF, SLAM, odometry, sensor fusion packages (*)
│   │   ├── calibration/           # Wheel odometry and sensor extrinsic calibration tools
│   │   │   └── odom_calibration/  # Ground tests for wheel_radius / track_width
│   │   ├── hardware/              # Hardware interfaces, drivers, bridges
│   │   │   ├── roboteq_driver/    # Own driver: motors + encoders
│   │   │   ├── hokuyo_bringup/    # Config/launch for an apt driver (urg_node)
│   │   │   └── realsense_bringup/ # Config/launch for an apt driver (realsense2_camera)
│   │   ├── web/                   # Browser-based operator tools (e.g. map_editor); not in the
│   │   │                          #  control loop, talk to the robot only via files and ROS services (*)
│   │   └── interfaces/            # Custom msgs, srvs, actions (*)
│   ├── third_party/               # Non-ROS vendor C++ SDKs (relocatable) (*)
│   │   ├── include/               # Header files (.h, .hpp)
│   │   ├── lib/                   # Prebuilt shared/static libraries (.so, .a)
│   │   └── src/                   # Raw vendor source code to compile internally
│   ├── maps/                      # Static map assets (.yaml, .pgm) (*)
│   ├── scripts/                   # Setup, export, deployment scripts (*)
│   │   ├── setup_deps.sh          # Installs host-level apt prerequisites
│   │   └── requirements.txt       # Tracked PyPI dependencies
│   ├── docs/                      # Project-wide docs not tied to one package
│   ├── archive/                   # Superseded docs, old scripts, vendor manuals
│   ├── test_logs/                 # Field test recordings, ignored in VCS
│   ├── build/                     # Ignored in VCS
│   ├── install/                   # Ignored in VCS
│   └── log/                       # Ignored in VCS
└── config/                        # Host OS level configuration backups
    └── 99-agv-devices.rules       # Persistent udev rules for serial/USB sensors
```

(*) Created only when first needed; do not add empty placeholder directories.
Where each piece of a sensor lives (driver/config package, mounting pose, system launch) is defined in `CONVENTIONS.md`, section 9.

---

## 2. Dependency Installation Protocol (Order of Precedence)

When adding ANY new library or dependency, the agent MUST evaluate the package type against the following rules:

### A. ROS 2 Packages & System C++ Dependencies
1. **Rule 1 (Apt Preferred):** Always check if an official Debian package exists:
   - ROS 2 packages: `ros-jazzy-<package-name>`
   - C++ system libs: `lib<library-name>-dev`
2. **Rule 2 (Declare in package.xml):** Never manually install dependencies without adding them to the consuming package's `package.xml`:
   ```xml
   <depend>libserial</depend>
   <depend>nav2_msgs</depend>
   ```
   Resolve system-wide using:
   ```bash
   rosdep install --from-paths src --ignore-src -r -y
   ```

### B. Vendor / Proprietary C++ SDKs (Non-ROS, Non-Debian)
If an industrial driver/SDK (e.g., Roboteq, Pizzato, proprietary PLC C++ API) comes as a `.tar.gz`, source tree, or raw `.so`:
- **Placement:** Place directly under `~/agv_ws/third_party/<vendor_name>/`.
- **Linking Rule:** In the consumer node's `CMakeLists.txt`, link using relative paths to preserve portability:
  ```cmake
  # DO NOT USE ABSOLUTE PATHS LIKE /home/user/...
  set(THIRD_PARTY_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../../third_party/<vendor_name>")
  target_include_directories(${PROJECT_NAME}_node PRIVATE ${THIRD_PARTY_DIR}/include)
  target_link_libraries(${PROJECT_NAME}_node PRIVATE ${THIRD_PARTY_DIR}/lib/libvendor.so)
  ```

### C. Python Libraries
Ubuntu 24.04 strictly enforces **PEP 668** (`EXTERNALLY-MANAGED`).
1. **System Repositories (First Choice):**
   ```bash
   sudo apt install python3-<library-name>
   ```
2. **Pip Packages (Strict Isolation):**
   If a package is only available on PyPI:
   - Check if `~/.venv/agv_env` exists. If not, instantiate it with:
     ```bash
     python3 -m venv ~/.venv/agv_env --system-site-packages
     ```
   - Install within the venv:
     ```bash
     ~/.venv/agv_env/bin/pip install <package-name>
     ```
   - Update `~/agv_ws/scripts/requirements.txt` immediately:
     ```bash
     ~/.venv/agv_env/bin/pip freeze > ~/agv_ws/scripts/requirements.txt
     ```
   - **BANNED:** Never run `pip install --break-system-packages` on production machines.

---

## 3. Hardware Interfacing & Serial Ports (udev Rules)

- Hardcoded serial ports (such as `/dev/ttyUSB0` or `/dev/ttyACM0`) are strictly forbidden in configuration/launch files.
- Port bindings MUST reference symlinks created by `/etc/udev/rules.d/99-agv-devices.rules` (e.g., `/dev/agv_lidar`, `/dev/agv_motor_driver`).
- When introducing a new USB/serial hardware component, query its attributes:
  ```bash
  udevadm info -a -n /dev/ttyUSBX | grep -E 'idVendor|idProduct|serial'
  ```
- Add the corresponding rule to `~/config/99-agv-devices.rules` and reload:
  ```bash
  sudo udevadm control --reload-rules && sudo udevadm trigger
  ```
- Devices that are not serial ports need no symlink, but must still be identified by a stable
  attribute, never by enumeration order:
  - Ethernet sensors (Hokuyo lidar): fixed IP address in the sensor package's YAML.
  - RealSense cameras: `serial_no` parameter (required once more than one camera is attached).

---

## 4. Portability & Export Protocol

To ensure the workspace can be cloned or migrated to another Cincoze PC without manual surgery:

1. **VCS Snapshot:** When adding new git-based packages into `src/`, record them via `vcs`:
   ```bash
   cd ~/agv_ws && vcs export src > agv.repos
   ```
2. **Ignored Directories:** Never export or copy `build/`, `install/`, or `log/`.
3. **Execution Verification:** Any newly added package must compile cleanly using:
   ```bash
   cd ~/agv_ws
   colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release
   ```
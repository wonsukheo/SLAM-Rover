# Autonomous LiDAR Rover (Senior Design)

Autonomous mapping, navigation, and frontier exploration rover built on **Ubuntu 24.04**, **ROS 2 Jazzy**, **RPLIDAR A1**, and an **Arduino Due**, with a web-based control interface powered by **rosbridge WebSocket**.

---

## Hardware & Software Stack

* **Compute:** Linux Raspberry Pi 5, Ubuntu 24.04 LTS (Noble Numbat)
* **Middleware:** ROS 2 Jazzy Jalisco
* **Microcontroller:** Arduino Due (firmware in `mcu_arduino.ino`; GPIO pin assignments are defined at the top of the sketch)
* **LiDAR:** Slamtec RPLIDAR A1
* **Autonomy Stack:** `slam_toolbox`, `nav2`, `explore_lite` (`m-explore-ros2`)
* **UI / Comms:** `rosbridge_suite` (WebSocket) + `rover_gui/index.html`

---

## Expected Project Layout

Place your ROS 2 package files inside `~/ros2_ws/src/<your_pkg_name>/` (remove any unused test files such as `foo.py`):

```text
~/
├── rover_gui/
│   └── index.html                  # Web GUI frontend
└── ros2_ws/
    └── src/
        ├── m-explore-ros2/         # Cloned from GitHub (explore_lite)
        └── <your_pkg_name>/
            ├── CMakeLists.txt
            ├── package.xml
            ├── launch/
            │   └── full_rover.launch.py
            ├── config/
            │   ├── nav2_params.yaml
            │   ├── mapper_params.yaml
            │   └── explore_params.yaml
            └── scripts/            
                ├── rover_master_node.py
                └── rover_gui_node.py
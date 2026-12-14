# Autonomous LiDAR SLAM Rover, UTA Senior Design (26SU-FALL), capstone project

A **self-pitched** UTA Computer Engineering Senior Design capstone project (Summer–Fall 2026) designed to bridge low-level embedded hardware integration with high-level ROS 2 autonomy. Motivated by the need for 24/7 indoor patrol in the Engineering Research Building (ERB), I proposed, architected, and built a 4x4 skid-steer rover capable of GPS-denied 2D SLAM mapping, dynamic obstacle avoidance, and autonomous frontier exploration.

---

## Autonomous Exploration Demo

[![Autonomous Exploration Demo](./rover_standing_pic.jpg)](https://youtu.be/w4Crt8Erx0s)

**[Watch Demo Video: Autonomous Exploration of Room 208 (YouTube)](https://youtu.be/w4Crt8Erx0s)**

With all hardware and sensors integrated, the rover autonomously explored Room 208 from start to finish—avoiding obstacles and clearing every frontier to generate a complete, drift-free 2D occupancy grid map.

---

## System Architecture

To keep high-level path planning isolated from time-critical motor and sensor control, the system uses a split-compute architecture across three layers (see [`poster_LidarRover.pdf`](./poster_LidarRover.pdf) and [`circuit_diagram.png`](./circuit_diagram.png)):

* **Operator & Monitoring Layer:** Browser-based Web GUI (`rosbridge_suite` WebSocket) for live SLAM/costmap visualization, CPU/RAM/thermal telemetry, and E-Stop control, paired with a wireless PS5 controller for instant manual override.
* **High-Level Autonomy Layer (Raspberry Pi 5 — Ubuntu 24.04 / ROS 2 Jazzy):** Runs `slam_toolbox` (RPLiDAR A1), `explore_lite` for frontier detection, and `Nav2` for path planning. A custom bridge node (`rover_master_node.py`) multiplexes commands, enforces E-Stop/watchdog safety, and computes 20 Hz calibrated wheel odometry.
* **Low-Level Hardware Layer (Arduino Due):** Communicates with the Pi over 115200-baud UART with a 500 ms hardware watchdog. Drives the Sabertooth 2x25 motor controller via packetized serial, reads four hardware-interrupt wheel encoders and two HC-SR04 ultrasonic sensors, and drives onboard mode-indicator LEDs.

---

## Engineering Troubleshooting (Poster Page 2)

Building a physical autonomous robot exposed real-world hardware and kinematic issues that never show up in simulation. Below are the three major bottlenecks I diagnosed and resolved:

### Case 1: Overcoming MCU Constraints & Motor EMI Jitter
* **Initial Setup:** Started with an Arduino Uno (only 2 hardware interrupt pins and 1 hardware UART) driving motors via analog/RC PWM signals.
* **Problem:** High-current motor wires generated severe electromagnetic interference (EMI), causing motor jitter, missed encoder ticks, and lost odometry during acceleration. Relying on `SoftwareSerial` further destabilized communication.
* **Solution:** Upgraded to an **Arduino Due** (54 hardware interrupt pins, 4 independent hardware UARTs) and switched the Sabertooth 2x25 driver to a **Packetized Serial Protocol** with digital checksums to reject noise.
* **Result:** Jitter-free, deterministic motor control and reliable 20 Hz encoder telemetry.

### Case 2: Skid-Steer Odometry Desync & SLAM Map Corruption
* **Initial Setup:** Configured ROS 2 odometry using the rover's physical dimensions (`0.47 m` track width, `12 cm` wheel radius).
* **Problem:** Because 4x4 skid-steering suffers from heavy lateral tire scrub during in-place turns, a commanded 360-degree rotation physically turned less than 360 degrees. This caused severe rotational drift and "hallucinated" overlapping walls in `slam_toolbox` and `Nav2`.
* **Solution:** Empirically calibrated a **0.81 m Virtual Track Width** (`wheel_base = 0.81`) inside `rover_master_node.py` to match the real-world rotation rate:

```python
d_theta = (d_right - d_left) / wheel_base
```

* **Result:** Exact synchronization between physical turns and calculated odometry, producing clean, drift-free SLAM maps and smooth autonomous navigation.

### Case 3: Power Transients & SD Card Corruption
* **Initial Setup:** Powered the entire rover from a 22.2 V LiPo battery through an inline protection switch.
* **Problem:** When battery voltage sagged below `22.2 V`, high-current motor transients triggered sudden low-voltage cutoffs. Cutting power mid-write corrupted the Raspberry Pi 5's Linux root filesystem (`fsck` boot failure / `(initramfs)` shell).
* **Solution:** Established a strict shutdown and recovery workflow:
  1. **Software First:** Run `sudo poweroff` for a graceful OS unmount before cutting power.
  2. **Hardware Second:** Toggle the physical battery switch only after the Pi fully halts.
  3. **Disaster Recovery:** Maintained verified master SD card disk image backups (`.img`) for rapid recovery.
* **Result:** Zero boot failures and fast, repeatable system recovery.

---

## What I Learned

* **Hardware–Software Co-Design:** Learned how to architect a real-time robotics system from scratch—separating deterministic bare-metal firmware (interrupts, watchdogs, serial framing) from asynchronous Linux/ROS 2 autonomy.
* **Real-World Physics vs. Textbook Math:** Discovered that ideal differential-drive equations break down on a 4x4 skid-steer chassis; calibrating a virtual track width to absorb tire scrub was the single biggest unlock for reliable SLAM.
* **EMI & Power Integrity Matter:** Gained hands-on experience diagnosing noise-induced jitter and voltage-sag brownouts, reinforcing why digital checksums, isolated logic power, and graceful Linux shutdowns are non-negotiable in embedded robotics.
* **End-to-End Ownership:** Taking a self-pitched idea from initial proposal (`SD1_ProjectPitch`) through formal engineering specs, reverse-engineering chassis wiring, and live autonomous demos taught me how to scope, document, and deliver a complex system across iterative sprints.

---

## Repository Structure

```text
SLAM-Rover/
├── SD1_ProjectPitch/       # Original self-pitched project proposal (.pptx, .docx)
├── Source Code/            # ROS 2 nodes, launch/YAML configs, Arduino Due firmware, Web GUI
├── Documentation/          # Project Charter, SRS, Architectural & Detailed Design Specs
├── reference/              # Hardware datasheets (Arduino Due, Jaguar 4x4, RPLiDAR A1, Sabertooth 2x25, HC-SR04)
├── circuit_diagram.png     # Full system wiring & power distribution schematic
└── poster_LidarRover.pdf   # Senior Design showcase poster (Architecture & Troubleshooting)
```

> For ROS 2 workspace setup and launch commands, see [`Source Code/ReadMe.txt`](./Source%20Code/ReadMe.txt) and [`Source Code/command.txt`](./Source%20Code/command.txt).

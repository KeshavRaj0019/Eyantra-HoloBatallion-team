# eYRC 2025-26 · Holo Battalion · Team HB_2708

> **e-Yantra Robotics Competition (eYRC) 2025-26**, theme **Holo Battalion (HB)**, Team **HB_2708**, Sep 2025 – Mar 2026.
> eYRC is a national robotics competition run by **e-Yantra, IIT Bombay**, in which teams solve a series of graded tasks, first in simulation and then on real hardware.
>
> This repository contains our solutions together with the base code that e-Yantra provided. e-Yantra holds the rights to the theme and its material. That is why this repository is private.

---

## Contents

- [Team](#team)
- [The competition](#the-competition)
- [Tasks](#tasks)
- [How our solution works](#how-our-solution-works)
- [Hardware](#hardware)
- [Repository layout](#repository-layout)
- [Building and running](#building-and-running)
- [Credits and licensing](#credits-and-licensing)

---

## Team

Team HB_2708:

- Nitye Gupta ([@Nitye](https://github.com/Nitye))
- Keshav ([@KeshavRaj0019](https://github.com/KeshavRaj0019))
- Sanidhya Ojha ([@SanidhyaOjha](https://github.com/SanidhyaOjha))
- Rup ([@rnrc](https://github.com/rnrc))

---

## The competition

The material below is based on e-Yantra's public theme repository ([eYantra-Robotics-Competition/eyrc-25-26-holo-battalion](https://github.com/eYantra-Robotics-Competition/eyrc-25-26-holo-battalion)) and on our own submissions. The official theme documents are no longer online. Anything marked *(inferred)* comes from the code, not from the rulebook.

### Theme in one paragraph

Three small **holonomic robots** (named **Crystal**, **Frostbite** and **Glacio**) work as a team in a miniature warehouse. A single **overhead camera** looks down on an 8 ft × 8 ft arena. It locates the robots and the coloured crates through **ArUco markers**. A laptop running **ROS 2** plans and commands every robot. Each robot drives on three omni wheels, picks up a crate with an electromagnet on a small 2-joint arm, and delivers it to the drop zone that matches the crate's colour (**D1**: red, **D2**: green, **D3**: blue). Finally, it returns to its dock without colliding with the others. Scores reward correct deliveries and stacking and penalise collisions *(scoring details inferred from the evaluators)*.

### Key elements

| Element | Details |
|---|---|
| Robots | 3 × holonomic, 3 omni wheels at 120°, 2-DOF arm (base + elbow) with solenoid electromagnet, IR proximity sensor to detect a crate |
| Arena | 8 ft × 8 ft (2438.4 mm) warehouse floor with drop zones D1/D2/D3 and one dock per robot |
| Localisation | Overhead camera (2.44 m high) + ArUco `DICT_4X4_50`. The 4 corner markers give a pixel → mm homography. Each robot and crate carries its own marker. |
| Crates | 5 cm foam cubes (red / green / blue) with a metal plate so the electromagnet can lift them |
| Software | Ubuntu 22.04, ROS 2 Humble, Ignition Gazebo Fortress, Python (rclpy), OpenCV |
| Robot ↔ laptop | ESP32 on each robot, Wi-Fi + MQTT (Mosquitto broker on the laptop, port 1883) |

### Progression

The competition is split into stages. Each stage builds on the previous one:

1. **Basics**: environment setup and a 2D simulator (Task 0, 1a).
2. **Simulation in Gazebo**: perception from a simulated overhead camera, then control of one robot and then three (Tasks 1b–2b).
3. **Hardware**: building the robots, calibrating the real camera, then running perception and control on the real robots (Tasks 3–5).
4. **Finale**: the full warehouse run on the real arena (Task 6 / Finale).

---

## Tasks

| Task | When | What had to be done | e-Yantra provided | Our work in this repo |
|---|---|---|---|---|
| **0** | Sep 2025 | Install and verify the toolchain: Ubuntu 22.04, ROS 2 Humble, Gazebo Fortress, Python 3.10 | `eyantra-autoeval` checker | none (environment check only) |
| **1a** | Sep–Oct 2025 | In a turtlesim-like 2D simulator (`eyantrasim`), drive the 3 robots to target coordinates obtained from a service, then record a rosbag of their poses | `eyantrasim`, `eyantrasim_msgs`, `sim_control.py` skeleton | `submissions/task_1/HB_2708_sim_control.py` (+ bag in `task_1a/`) |
| **1b** | Oct 2025 | **Perception** in Gazebo: undistort the overhead image, detect the ArUco corner markers, compute the homography, then publish the robot and crate poses on `/bot_pose` and `/crate_pose` | `hb_description` world + models, `holonomic_perception.py` skeleton, `box_placer_1b` / `autoeval_1b` binaries | `submissions/task_1/HB_2708_holonomic_perception.py` (+ bag) |
| **1c** | Oct 2025 | **Control** of one simulated holonomic robot through fixed waypoints: PID on x, y, θ plus inverse kinematics to the 3 wheel velocities | `task_1c` world, controller skeleton | `submissions/task_1/HB_2708_holonomic_controller.py` (+ bag) |
| **2a** | Oct–Nov 2025 | **Pick and place** with one robot (Crystal) in the warehouse world. Crates are attached and detached with a Gazebo link-attacher plugin. | Warehouse world, `box_placer_2a`, `libignition_link_attacher.so`, `linkattacher_msgs` | `submissions/task_2a/`, `hb_control/src/holonomic_controller.py` |
| **2b** | Nov 2025 | **Multi-robot** pick and place: all 3 robots, crate allocation, drop zones D1/D2/D3 | `box_placer_2b`, multi-robot spawn launch files | `submissions/task_2b/`, `hb_control/src/multiholonomic_controller.py` |
| **3** (3a–3c) | Nov–Dec 2025 | Build the robots from the kit and test each subsystem (motors, electromagnet, IR sensor, Wi-Fi). Calibrate the real overhead camera (**3c**). *(3a/3b inferred from the test scripts)* | `hardware_test_scripts/`, `hb_testing` camera test package | `submissions/task_3c/` (calibration image + intrinsics, 1920×1080) |
| **4a** | Dec 2025 – Jan 2026 | Perception on **real hardware**: publish live robot and crate poses from the real camera | `evaluator` (task4a) | `hb_hardware` (perception, camera, MQTT bridge), `submissions/task_4a/` |
| **4b** | Jan – Feb 2026 | Drive the **real robots** to their targets and docks | `evaluator` (task4b) | `hb_hardware` driver + allocator, `config/4b`, `submissions/task_4b/` |
| **5a** | Jan – Feb 2026 | Real-hardware delivery run: 2 red crates → D1, 2 green → D2, with collision penalties | `evaluator` (task5a) | `hb_hardware` (run with the 4a + 4b launch files), `submissions/task_5a/` |
| **5b** | Feb 2026 | Harder real-hardware run: 3 red → D1 (with a stacking bonus), 1 green → D2 | `evaluator` (task5b) | `hb_hardware` (run with the 4a + 4b launch files), `submissions/task_5b/` |
| **6 / Finale** | Feb – Mar 2026 | Full warehouse run *(details not public)* | `evaluator` (task6a, task6b, finale) | evaluators included for completeness. No Task 6 work here. |

The evaluators and the `box_placer_*` / `autoeval_*` / `hb_bridge` programs are compiled or obfuscated (PyArmor) binaries supplied by e-Yantra. They are included unchanged.

---

## How our solution works

### Simulation (Tasks 1–2): `hb_control`

- **Perception** (`holonomic_perception.py`): undistorts the camera image and detects ArUco markers with OpenCV. It maps pixel coordinates to arena millimetres with a homography from the four corner markers, then publishes `hb_interfaces/Poses2D` for robots and crates.
- **Control** (`holonomic_controller.py`, `multiholonomic_controller.py`): a PID loop on x, y and θ in the world frame. The result goes through the 3-wheel inverse kinematics to wheel velocities on `/forward_velocity_controller/commands`. A state machine sequences approach → attach → carry → detach. The multi-robot version assigns crates by colour to D1/D2/D3 and runs one controller per robot.

### Hardware (Tasks 3–5): `hb_hardware` + `firmware`

```
 USB camera ──► holonomic_perception ──► /bot_pose, /crate_pose
                                              │
              holonomic_allocator ◄── AssignCrate.srv ──┐
                                              ▼         │
                       holonomic_driver (one per robot) ┘   state machine:
                                              │              ORIENT → MOVE → PICK → DROP → DOCK
                         HardwareBotCmd / HWBotCmd.srv
                                              ▼
                              hb_communication (MQTT client)
                                              │  Wi-Fi, "state,value" commands
                                              ▼
                     ESP32 on each robot (firmware/final/*)
                     3 × continuous servos (wheels), 2 × servos (arm),
                     solenoid via MOSFET, IR sensor
```

- **`holonomic_perception.py`** runs the same ArUco + homography pipeline on the real camera, using the Task 3c calibration.
- **`holonomic_allocator.py`** is a service that hands out crates to robots (`AssignCrate.srv`).
- **`holonomic_driver.py`** runs one instance per robot, namespaced `crystal`, `frostbite` and `glacio`, with per-robot dock poses and thresholds from `config/<task>/<bot>.yaml`. It is a finite-state machine: orient at dock → move to crate → align → pick → orient to drop → move → drop → return → dock.
- **`hb_communication.py`** bridges ROS to MQTT.
- **`holonomic_watcher.py`** is a skeleton for multi-robot collision management that was started but not finished.
- **Firmware** (`firmware/final/esp_*_open_loop_pos_control`): turns high-level commands (turn to angle, move a distance in mm, pick or drop) into open-loop wheel and arm motions on the ESP32. It drives the electromagnet and reads the IR sensor.

---

## Hardware

The kit, as listed in e-Yantra's component checklist ([`docs/HB_Component_CheckList.pdf`](docs/HB_Component_CheckList.pdf)):

| Component | Qty |
|---|---|
| ESP32 | 3 |
| MG995 360° continuous servo (wheels) | 9 |
| 38 mm omni wheel | 9 |
| MG90S 180° servo (arm) | 6 |
| Solenoid (electromagnet) + MOSFET driver | 3 + 3 |
| IR proximity sensor | 3 |
| 2200 mAh 3S LiPo + XT60 cable | 3 + 3 |
| XL4015 buck converter | 3 |
| Switches | 3 |
| USB camera (overhead) + 5 m USB extension | 1 + 1 |
| 5 cm foam cubes + metal plates (crates) | 6 + 6 |
| LiPo charger, LiPo voltage tester, M3 bolts, jumpers, berg strips, chart paper | — |

---

## Repository layout

The repository root is a ROS 2 workspace `src/` folder: clone it into `<ws>/src/` and build with colcon. In the table, **[eY]** means provided by e-Yantra, **[eY+ours]** means e-Yantra's base edited by us, and **[ours]** means written by the team.

| Path | Source | Contents |
|---|---|---|
| `eyantrasim/`, `eyantrasim_msgs/` | [eY] | Task 1a 2D simulator |
| `hb_description/` | [eY+ours] | Gazebo worlds, robot xacro, models, task launch files. Our change: the perception node is enabled in the Task 2 launch files. |
| `hb_control/` | [eY+ours] | Simulation perception and controllers (Tasks 1–2) |
| `hb_interfaces/` | [eY+ours] | `Pose2D`, `Poses2D`, `BotCmd` [eY]; `HardwareBotCmd(Array)`, `AssignCrate`, `AssignTask`, `HWBotCmd` [ours] |
| `linkattacher_msgs/`, `libignition_link_attacher.so` | [eY] | Gazebo attach/detach used in Task 2 |
| `hb_hardware/` | [ours] | Real-robot stack (Tasks 4–5). `camera_testing.py` is adapted from e-Yantra's `hb_testing`. |
| `hb_testing/`, `hardware_test_scripts/` | [eY] | Camera test package and ESP32 subsystem test sketches |
| `evaluator/` | [eY] | Obfuscated local evaluators for Tasks 4a–6b and the finale |
| `firmware/final/` | [ours] | Final ESP32 firmware for each robot |
| `firmware/task_4/`, `firmware/dev/`, `firmware/tests/` | [ours] | Earlier firmware versions, MQTT and servo test sketches |
| `submissions/` | [ours] | What we submitted for each task (code + rosbags + calibration) |
| `docs/` | | Component checklist and camera settings |

Wi-Fi credentials in the firmware have been replaced with `YOUR_WIFI_SSID` / `YOUR_WIFI_PASSWORD`. Set them, and the laptop IP (`mqtt_server`), before flashing.

---

## Building and running

Requirements: Ubuntu 22.04, ROS 2 Humble, Ignition Gazebo Fortress (`ros-humble-ros-gz`), `ros-humble-gz-ros2-control`, Python 3 with `opencv-contrib-python` and `paho-mqtt`. Hardware runs also need the Mosquitto MQTT broker.

```bash
mkdir -p ~/hb_ws/src && cd ~/hb_ws/src
git clone https://github.com/Nitye/Eyantra-HB-team.git
cd ~/hb_ws && colcon build && source install/setup.bash
```

Simulation examples:

```bash
ros2 launch eyantrasim sim.launch.py             # Task 1a simulator
ros2 launch hb_description task_1c.launch.py     # single robot in Gazebo
ros2 launch hb_description task_2b.launch.py     # three robots + crates
ros2 run hb_control multiholonomic_controller.py
```

Hardware run (laptop and robots on the same Wi-Fi network; set `BROKER_IP` in `hb_hardware/src/hb_communication.py`):

```bash
ros2 launch hb_hardware task_4a_launch.py        # camera + perception + MQTT bridge
ros2 launch hb_hardware task_4b_launch.py        # drivers, allocator, watcher
ros2 launch evaluator task5a.launch.py           # e-Yantra local evaluator (task4a … task6b, finale)
```

The Task 5 runs used these same two launch files. The only change was the crate ID list in `holonomic_perception.py` (see `submissions/task_5a/` and `submissions/task_5b/`). `task_5a_launch.py`, `task_5b_launch.py` and `config/5a`, `config/5b` are unfinished stubs with empty parameter files and do not run. `perception_launch.py` starts only the camera and perception nodes.

Firmware: open a sketch from `firmware/final/` in the Arduino IDE with ESP32 board support and the `ESP32Servo` and `PubSubClient` libraries.

---

## Credits and licensing

- **Theme, simulator, worlds, models, evaluators and test scripts:** e-Yantra, IIT Bombay. Theme developers: Srivenkateshwar, Bhavik Jain and Sahil Shinde. The original commits are kept in this repository's history. e-Yantra's theme repository carries no top-level license, and its packages declare Apache-2.0, BSD, or no license. All rights to that material remain with e-Yantra.
- **Team HB_2708:** everything marked [ours] above.

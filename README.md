# robotlearningblock — Digital Robot Judge (DR.J)

Open-source, Internet-connected **electronic task boards** for benchmarking robot (and human) manipulation skills. An on-board M5Stack (ESP32) controller detects when each task element reaches its goal state, times every subtask, and reports results to a web dashboard, REST API, and ROS 2. The boards are used in the [Robothon Grand Challenge](https://www.robothon-grand-challenge.com) and the [euROBIN Manipulation Skill Versatility Challenge](http://sites.google.com/view/eurobin-msvc/home).

Board generations: **TBv2021** (also used in 2022), **TBv2023**, **TBv2025**.

## Repository layout

| Path | Contents |
|------|----------|
| [idf/taskboard/](idf/taskboard/) | Current ESP-IDF firmware: configurable task protocols, REST API + web UI, micro-ROS / ROS 2 integration, leaderboard logging, OTA updates. Includes a dev container |
| [arduino/](arduino/) | Legacy Arduino firmware for M5StickC Plus / Plus2 (Kaa IoT dashboard telemetry), test sketches, and a prebuilt binary bundle |
| [python/](python/) | USB serial logger to CSV (`read-serial.py`), test servers/clients, and a Kaa client simulator |
| [assets/CAD-files/](assets/CAD-files/) | OBJ/MTL models of each task board (eTB2021, eTB2023, eTB2025) for simulation |
| [assets/manufacturing/](assets/manufacturing/) | 3D-print and CNC files per board version |
| [assets/images/](assets/images/), [assets/gifs/](assets/gifs/) | Trial protocols, wiring diagrams, architecture and dashboard figures |
| [datasheets/](datasheets/) | Schematics and component datasheets (M5StickC, PbHUB, etc.) |

## ESP-IDF firmware at a glance

- **Data model:** a **Task** (sequential, parallel, or simultaneous) is an ordered set of **TaskSteps**. Each step is met when a **Sensor** reading matches an expected **SensorMeasurement** (boolean, analog, or 3D vector).
- **Interfaces:**

| Action | REST API | ROS 2 |
|--------|----------|-------|
| Task board status | `/taskboard_status` | topic `/robothon_taskboard_status` |
| Current task status | `/task_status` | topic `/robothon_task_status` |
| Execute a task (empty goal = default task) | — | action `/taskboard_execute_task` |
| Leaderboard | `/leaderboard` | — |
| Configure micro-ROS agent | `/microros` | — |

- The web UI is served at `http://<board-ip>/`. Custom ROS 2 messages and example nodes are in [idf/taskboard/extra_ros_packages/](idf/taskboard/extra_ros_packages/).

## Quick start (ESP-IDF firmware)

**1. Build and flash** (ESP-IDF v5.3 Docker image):

```bash
docker run -it --rm -v /dev:/dev --privileged espressif/idf:release-v5.3
pip3 install catkin_pkg lark-parser colcon-common-extensions empy==3.3.4
git clone https://github.com/peterso/robotlearningblock && cd robotlearningblock
git submodule update --init --recursive
cd idf/taskboard
idf.py menuconfig   # select M5Stack hardware + partition CSV (partitions_stickcplus.csv for StickC Plus 4MB)
idf.py build flash monitor
```

**2. Connect to WiFi:** hold the **red + blue** buttons during boot to start provisioning. Join the `Robothon Task Board XXX` network and open the IP address shown on the screen to enter your WiFi credentials.

**3. Connect to a ROS 2 network:** start a micro-ROS agent on a PC on the same network. The agent version must match your ROS 2 distro.

```bash
docker run -it --rm --privileged --net=host --ipc host \
  microros/micro-ros-agent:$ROS_DISTRO udp4 --port 8888 -v4
```

Open the board's web UI (`http://<board-ip>/`) and set the agent's IP address and port (8888). Then check that it works:

```bash
ros2 topic echo /robothon_taskboard_status
```

To send tasks from ROS 2, build the example nodes:

```bash
cd idf/taskboard/extra_ros_packages && colcon build && source install/local_setup.bash
ros2 run robothon_taskboard_default_task_sender goal_sender
```

**4. Run trials with the buttons:**

| Action | Trigger |
|--------|---------|
| Start default task | Button B |
| Start default task (human mode) | Button B + Power |
| Cancel current task | Button A |
| Local mode (no WiFi) | Hold Button A during boot |
| Reset WiFi / provisioning | Hold red + blue buttons during boot |

For data recording, OTA updates, and web UI development, see the [firmware README](idf/taskboard/README.md).

## Quick start (legacy Arduino firmware)

1. Turn on the controller by holding the power button for 2 s, or by plugging in USB-C.
2. Join the `AutoConnectAP-task-board-###` network (password `robothon`) and enter your WiFi credentials at `192.168.4.1`.
3. Put all components in their start positions. Press **Button A** to start a trial and **Button B** to reset the clock. Hold Button A while powering on for offline mode.

More details are in [arduino/README.md](arduino/README.md) and the full original documentation in [README_OLD.md](README_OLD.md).

## Citation

So et al., *Digital Robot Judge: Building a Task-centric Performance Database of Real-World Manipulation With Electronic Task Boards*, IEEE Robotics & Automation Magazine, 2023. [DOI: 10.1109/MRA.2023.3336473](https://doi.org/10.1109/MRA.2023.3336473)

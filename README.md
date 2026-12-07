# Car–Drone Robot Simulation (Gazebo Harmonic + ROS 2 Jazzy)

Graduation project: a tracked ground robot that transforms into a quadcopter. This repository is a
**colcon workspace**: clone it, `colcon build`, and start the simulation with **`ros2 launch`**. All robot
topics are available as **ROS 2 topics**, so planning, perception and localization code can be normal
ROS 2 nodes (`rclpy` / `rclcpp`) that don't need to know about Gazebo.

```
ros2 launch car_drone_sim sim.launch.py world:=apartment
```

```
car-drone-simulation/            <- workspace root (build/, install/, log/ appear here, not uploaded)
├── README.md                    this file (ROS 2 usage)
├── setup_workspace.sh           optional: build in ~/car_drone_ws instead (see §2)
└── src/
    ├── car_drone_sim/           ROS 2 package: launch file, topic bridge, FC relay
    ├── car_drone_joint_test/    the simulation: robot model, worlds, flight controller, robot.py, docs
    └── apartment_env/           furnished 12 x 9 m apartment world
```

More docs: `src/car_drone_joint_test/README.md` (simulation, robot.py commands),
`src/car_drone_joint_test/INTERFACE.md` (topic meanings), `src/apartment_env/README.md` (apartment),
`src/car_drone_joint_test/PROJECT_STATUS.md` (status and test results).
`bash launch.sh <world>` and `python3 robot.py …` inside `src/car_drone_joint_test` work without ROS too.

---

## 1. Requirements

| Item | Version | Install / check |
|---|---|---|
| Ubuntu | 24.04 (native or WSL 2) | `lsb_release -a` |
| ROS 2 | **Jazzy** (desktop) | [docs.ros.org/en/jazzy/Installation](https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html) |
| Gazebo | **Harmonic** (gz sim 8) | `gz sim --version` |
| ROS ↔ Gazebo packages | `ros_gz` | `sudo apt install ros-jazzy-ros-gz` |
| Gazebo Python bindings (for `robot.py` and the FC relay) | gz-transport13 / gz-msgs10 | `sudo apt install python3-gz-transport13 python3-gz-msgs10` |
| colcon | any | `sudo apt install python3-colcon-common-extensions` |

Check everything at once:
```bash
source /opt/ros/jazzy/setup.bash
ros2 pkg prefix ros_gz_bridge && gz sim --version && python3 -c "import gz.transport13, gz.msgs10; print('gz python OK')"
```

---

## 2. First-time setup (once per computer)

1. **Clone** (inside Ubuntu/WSL; the home folder is fastest):
   ```bash
   cd ~
   git clone <repo-url> car-drone-simulation
   ```

2. **Optional: rebuild the C++ plugins and worlds.** The compiled plugins (`plugins/build/*.so`, for Ubuntu 24.04 +
   Gazebo Harmonic) and generated worlds are in the repo, so this is only needed if Gazebo reports a plugin error,
   or after C++ / `robot_params.json` changes (`build.py plugins` needs `sudo apt install libgz-sim8-dev libgz-plugin2-dev g++ pkg-config`):
   ```bash
   cd ~/car-drone-simulation/src/car_drone_joint_test
   python3 build.py plugins
   python3 build.py worlds
   ```

3. **Build the workspace**:
   ```bash
   cd ~/car-drone-simulation
   source /opt/ros/jazzy/setup.bash
   colcon build --symlink-install
   ```
   Only `car_drone_sim` is a ROS package; `car_drone_joint_test` and `apartment_env` have a `COLCON_IGNORE`
   file, so colcon skips them.

4. **Source the workspace** in every new terminal, or add this line to `~/.bashrc` once:
   ```bash
   source ~/car-drone-simulation/install/setup.bash
   ```

> **Repo on a Windows drive (`/mnt/c`, `/mnt/d`)?** Building there works but is slow. Instead run
> `bash setup_workspace.sh`: it makes `~/car_drone_ws/src/car_drone_sim` a link to `src/car_drone_sim` and
> builds there; then source `~/car_drone_ws/install/setup.bash`.
>
> **Moved the repo?** The build remembers where the simulation is
> (`install/car_drone_sim/share/car_drone_sim/project_dir.txt`). Run `colcon build` (or `setup_workspace.sh`)
> again, or for one run `export CAR_DRONE_DIR=/path/to/src/car_drone_joint_test`.

---

## 3. Running

**Terminal 1: simulation + bridge**
```bash
source ~/car-drone-simulation/install/setup.bash
ros2 launch car_drone_sim sim.launch.py world:=apartment
```

| Argument | Default | Values / meaning |
|---|---|---|
| `world` | `robot` | `robot`, `flight`, `apartment`, `joint_test`, `sensor_test`, `lift_test`, `altitude_test` (files in `worlds/`) |
| `gui` | `true` | `false` = no Gazebo window (headless; sensors still work, faster) |
| `paused` | `false` | `true` = start paused, press ▶ Play in Gazebo |
| `bridge` | `true` | `false` = Gazebo only, no ROS topics |
| `cameras` | `true` | `false` = don't bridge D435i image/depth/point cloud (saves a lot of CPU) |

Examples:
```bash
ros2 launch car_drone_sim sim.launch.py                                   # full robot on the ground
ros2 launch car_drone_sim sim.launch.py world:=flight                     # drone mode, ready to fly
ros2 launch car_drone_sim sim.launch.py world:=apartment cameras:=false   # indoor tests, lighter
ros2 launch car_drone_sim sim.launch.py gui:=false                        # headless (CI / weak laptop)
```
Closing the Gazebo window, or pressing Ctrl+C, stops everything.

**Terminal 2: your nodes or command-line tests**
```bash
source ~/car-drone-simulation/install/setup.bash
ros2 topic list
```

What the launch starts:

| Process | What it does |
|---|---|
| `gz sim` | the world from `src/car_drone_joint_test/worlds/<world>.sdf` (resource and plugin paths set automatically) |
| `car_drone_bridge` (`ros_gz_bridge/parameter_bridge`) | the topics in `config/bridge.yaml` + `/clock` |
| `car_drone_fc_bridge` (`fc_bridge.py`) | the two FC topics the standard bridge can't convert (`Double_V` ↔ `Float64MultiArray`) |

---

## 4. ROS 2 topics

All units are SI. Axes: +X forward, +Y left, +Z up. Full meaning of each topic: `src/car_drone_joint_test/INTERFACE.md`.

### Inputs (your node publishes)

| Topic | ROS type | Meaning |
|---|---|---|
| `/car_drone/left_wheel_speed` | `std_msgs/msg/Float64` | left track, rad/s (+ forward), max 10. Publish ≈ 20 Hz; send 0 to stop |
| `/car_drone/right_wheel_speed` | `std_msgs/msg/Float64` | right track, rad/s |
| `/car_drone/tilt` | `std_msgs/msg/Float64` | pod angle target, rad: `0` car, `1.5708` drone. **Ramp it** ≤ 0.157 rad/s (real actuator ≈ 10 s), or use `python3 robot.py drone` / `car` |
| `/car_drone/fc/arm` | `std_msgs/msg/Bool` | `true` arm (only when pods > 80°), `false` motors off |
| `/car_drone/fc/command` | `std_msgs/msg/Float64MultiArray` | `[roll rad, pitch rad, yaw_rate rad/s, climb m/s]`, ≥ 10 Hz. After 0.5 s with no command the FC hovers level |
| `/car_drone/flight/motor_speed` | `actuator_msgs/msg/Actuators` | raw motor speeds rad/s `[LF, LR, RF, RR]` (ignored once the FC has armed) |

### Outputs (your node subscribes)

| Topic | ROS type | Rate | Sensor |
|---|---|---|---|
| `/car_drone/lidar/scan` | `sensor_msgs/msg/LaserScan` | 5.5 Hz | RPLIDAR A1M8, 0.15–12 m |
| `/car_drone/d435i/image` | `sensor_msgs/msg/Image` | 15 Hz | D435i RGB 640×480 (`cameras:=true`) |
| `/car_drone/d435i/depth_image` | `sensor_msgs/msg/Image` (32FC1, m) | 15 Hz | D435i depth (`cameras:=true`) |
| `/car_drone/d435i/points` | `sensor_msgs/msg/PointCloud2` | 15 Hz | D435i point cloud (`cameras:=true`) |
| `/car_drone/d435i/camera_info` | `sensor_msgs/msg/CameraInfo` | 15 Hz | D435i calibration (`cameras:=true`) |
| `/car_drone/d435i/imu` | `sensor_msgs/msg/Imu` | 200 Hz | D435i IMU |
| `/car_drone/fc/imu` | `sensor_msgs/msg/Imu` | 250 Hz | flight-controller IMU |
| `/car_drone/fc/air_pressure` | `sensor_msgs/msg/FluidPressure` | 50 Hz | barometer |
| `/car_drone/fc/state` | `std_msgs/msg/Float64MultiArray` (20 values) | 50 Hz | FC telemetry: `t, armed, phase, roll, pitch, yaw, p, q, r, height, vz, roll_cmd, pitch_cmd, yaw_rate_cmd, climb_cmd, height_ref, w_lf, w_lr, w_rf, w_rr` |
| `/car_drone/wheel_states` | `sensor_msgs/msg/JointState` | sim rate | wheel encoders |
| `/car_drone/joint_states` | `sensor_msgs/msg/JointState` | sim rate | pod tilt angles + propellers |
| `/car_drone/odometry` | `nav_msgs/msg/Odometry` | 30 Hz | **ground truth**, for evaluation only (not on the real robot) |
| `/clock` | `rosgraph_msgs/msg/Clock` | sim rate | simulation time |

**Use simulation time** in your nodes, because Gazebo often runs slower than real time:
```bash
ros2 run my_pkg my_node --ros-args -p use_sim_time:=true
```
In a launch file, set `parameters=[{"use_sim_time": True}]`.

---

## 5. Quick tests from the command line

Run these in Terminal 2 after starting the `robot` world.

```bash
# see the LiDAR
ros2 topic echo --once /car_drone/lidar/scan --field ranges | head
ros2 topic hz /car_drone/lidar/scan

# drive forward 3 rad/s on both tracks (Ctrl+C stops publishing; the robot then stops)
ros2 topic pub -r 20 /car_drone/left_wheel_speed  std_msgs/msg/Float64 "{data: 3.0}" &
ros2 topic pub -r 20 /car_drone/right_wheel_speed std_msgs/msg/Float64 "{data: 3.0}"
kill %1

# where is the robot (ground truth)
ros2 topic echo --once /car_drone/odometry --field pose.pose.position

# pod angles
ros2 topic echo --once /car_drone/joint_states
```

Flying (pods must be unfolded first; `python3 robot.py drone` in `src/car_drone_joint_test` works fine next to ROS):
```bash
ros2 topic pub --once /car_drone/fc/arm std_msgs/msg/Bool "{data: true}"
ros2 topic pub -r 20 /car_drone/fc/command std_msgs/msg/Float64MultiArray "{data: [0.0, 0.0, 0.0, 0.5]}"   # climb 0.5 m/s
# Ctrl+C -> the FC hovers
ros2 topic echo /car_drone/fc/state --field data
```

Minimal Python node (drive in a circle):
```python
import rclpy
from rclpy.node import Node
from std_msgs.msg import Float64

class Circle(Node):
    def __init__(self):
        super().__init__("circle")
        self.l = self.create_publisher(Float64, "/car_drone/left_wheel_speed", 10)
        self.r = self.create_publisher(Float64, "/car_drone/right_wheel_speed", 10)
        self.create_timer(0.05, self.tick)          # 20 Hz

    def tick(self):
        self.l.publish(Float64(data=2.0))
        self.r.publish(Float64(data=4.0))

rclpy.init(); rclpy.spin(Circle())
```

**RViz2:** run `rviz2`, add *LaserScan* on `/car_drone/lidar/scan`, and set *Fixed Frame* to the scan's frame
(`ros2 topic echo --once /car_drone/lidar/scan --field header.frame_id`). TF for the whole robot isn't
published yet (see §7).

---

## 6. Troubleshooting

| Problem | Fix |
|---|---|
| `Package 'car_drone_sim' not found` | `source ~/car-drone-simulation/install/setup.bash` (or `~/car_drone_ws/...`) in this terminal |
| `Unknown world '…'` | world name typo, or worlds not generated → `python3 build.py worlds` in `src/car_drone_joint_test` |
| Robot doesn't fly / FC topics silent | plugins not built on this computer → `python3 build.py plugins` |
| Strange jumping numbers, robot "teleports" | **two simulations running** (e.g. `launch.sh` and `ros2 launch`). Close all: `pkill -f "gz sim"`, start one |
| `ros2 topic list` shows nothing from the sim | different `ROS_DOMAIN_ID` between terminals, or the launch isn't running |
| Very slow (real-time factor < 50 %) | `cameras:=false`, `gui:=false`, close other apps |
| Changed `robot_params.json` | `python3 build.py worlds`, then restart the launch (no colcon rebuild needed) |
| Changed `launch/` or `config/` | nothing to do (symlink install). New files → `colcon build` again |
| Moved the repo | `colcon build` again, or `export CAR_DRONE_DIR=.../src/car_drone_joint_test` |

---

## 7. Package files and next steps

```
src/car_drone_sim/
├── package.xml
├── CMakeLists.txt          also records where src/car_drone_joint_test is
├── launch/sim.launch.py
├── config/bridge.yaml      topic list (add a topic here to bridge it)
└── scripts/fc_bridge.py    FC command/state relay (Double_V ↔ Float64MultiArray)
```

**Adding a topic:** add an entry to `config/bridge.yaml` (ROS type ↔ Gazebo type, `GZ_TO_ROS` or
`ROS_TO_GZ`) and restart the launch. Supported pairs: [ros_gz_bridge README](https://github.com/gazebosim/ros_gz/tree/jazzy/ros_gz_bridge).

**Not done yet:**
- TF tree (`robot_state_publisher` + URDF, `odom → base_link`) for RViz/Nav2
- `cmd_vel` (geometry_msgs/Twist) node using the team kinematic model (`kinematics.py`) → wheel speeds
- ROS 2 versions of `robot.py drone/car/takeoff/goto` (as services or actions)

Tested 7 Dec 2026 (WSL Ubuntu 24.04, Jazzy, Gazebo 8.10): build OK, all topics listed, LiDAR, clock,
FC state and joint states received in ROS, and robot driven 0.53 m by ROS wheel-speed messages.

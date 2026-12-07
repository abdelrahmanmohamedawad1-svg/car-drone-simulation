# Car–Drone Simulation – Interface Sheet (for the whole team)

The simulation is the **robot body**. Your code talks to it only through the topics below.
The same commands will go to the real robot, so code written against the sim carries over.

All topics are Gazebo Transport topics (`gz topic -l` lists them). Units are SI.
**ROS 2:** `ros2 launch car_drone_sim sim.launch.py` bridges them all under the same names (ROS types in the repo root `README.md` §4).
Axes: +X forward, +Y left, +Z up.

---

## 1. Inputs (what your code sends)

| Mode | Topic | Message | Meaning |
|---|---|---|---|
| Ground | `/car_drone/left_wheel_speed` | `gz.msgs.Double` | Left track speed, rad/s, + = forward |
| Ground | `/car_drone/right_wheel_speed` | `gz.msgs.Double` | Right track speed, rad/s, + = forward |
| Transform | `/car_drone/tilt` | `gz.msgs.Double` | Pod angle target, rad: `0` = car, `1.5708` = drone. Ramp it at ≤ 0.157 rad/s (actuator speed, ~10 s per move) — `robot.py drone/car` does this |
| Flight (motors) | `/car_drone/flight/motor_speed` | `gz.msgs.Actuators` (`velocity[4]`) | Motor speeds, rad/s, order **LF, LR, RF, RR** |
| Flight (FC) | `/car_drone/fc/command` | `gz.msgs.Double_V` (`data[4]`) | `[roll rad, pitch rad, yaw_rate rad/s, climb_rate m/s]` → INAV-like FC model → motor speeds. Limits: ±30°, ±90°/s, ±2 m/s. Send at ≥ 10 Hz; after 0.5 s silence the FC hovers level |
| Flight (FC) | `/car_drone/fc/arm` | `gz.msgs.Boolean` | `true` = arm (only if pods are unfolded > 80°), `false` = motors off |
| Flight (motors) | `/car_drone/flight/motor_speed` | — | Ignored once the FC has armed (the FC owns the motors) |

- Keep publishing speed commands (≈20 Hz). Send 0 to stop.
- Wheel-speed limit: 10 rad/s (estimate, gear ratio unknown).
- The kinematic model (v, ω → wheel speeds) is the planning team's job. Their skid-steer model (`kinematics.py`, copy of `GP/model_2(skidsteer).py`) is wired in for testing: `python3 robot.py drive V W [s]` converts v, ω with `inverse()`, divides by the wheel radius (0.09 m) and publishes the two wheel-speed topics. Odometry uses `step()` with `/car_drone/wheel_states` + `/car_drone/fc/imu` (like the real robot); `/car_drone/odometry` is only for checking.
- Height is measured from where the robot was when armed.
- On the real robot, the Jetson sends the FC commands to the SpeedyBee F7 V3 (INAV) over MSP.

## 2. Outputs (what your code reads)

| Topic | Message | Rate | Real sensor it models |
|---|---|---|---|
| `/car_drone/lidar/scan` | `gz.msgs.LaserScan` | 5.5 Hz, 1450 pts, 0.15–12 m | RPLIDAR A1M8 |
| `/car_drone/d435i/image` | `gz.msgs.Image` (RGB 640×480) | 15 Hz | RealSense D435i colour |
| `/car_drone/d435i/depth_image` | `gz.msgs.Image` (float32 depth, m) | 15 Hz, 0.28–10 m | RealSense D435i depth |
| `/car_drone/d435i/points` | `gz.msgs.PointCloudPacked` | 15 Hz | RealSense D435i point cloud |
| `/car_drone/d435i/camera_info` | `gz.msgs.CameraInfo` | 15 Hz | D435i calibration |
| `/car_drone/d435i/imu` | `gz.msgs.IMU` | 200 Hz | D435i BMI055 |
| `/car_drone/fc/imu` | `gz.msgs.IMU` | 250 Hz | SpeedyBee F7 V3 BMI270 |
| `/car_drone/fc/air_pressure` | `gz.msgs.FluidPressure` | 50 Hz | SpeedyBee F7 V3 BMP280 |
| ~~`/car_drone/flow/image`~~ | — | — | Optical flow: **not on the robot** (can be switched on in `robot_params.json`) |
| ~~`/car_drone/rangefinder`~~ | — | — | Downward rangefinder: **not on the robot** (can be switched on) |
| `/car_drone/fc/state` | `gz.msgs.Double_V` (20 values) | 50 Hz | FC telemetry: `t, armed, phase, roll, pitch, yaw, p, q, r, height, vz, roll_cmd, pitch_cmd, yaw_rate_cmd, climb_cmd, height_ref, w_lf, w_lr, w_rf, w_rr`. Phase 0 disarmed, 1 ground idle, 2 flying, 3 failsafe |
| `/car_drone/odometry` | `gz.msgs.Odometry` | 30 Hz | Simulator **ground truth** (for testing/evaluation) |
| `/car_drone/wheel_states` | `gz.msgs.Model` | sim rate | Wheel encoders (MT6701) |
| `/car_drone/joint_states` | `gz.msgs.Model` | sim rate | Pod angles + propeller joints |

Notes: the sim D435i uses the depth field of view (87°) for colour too (real colour is 69°).
No optical flow or rangefinder on the robot: indoor height comes from the barometer, and sideways drift must be corrected by the Jetson's position controller using localization.

## 3. Robot numbers (current values, see `robot_params.json`)

| Item | Value | Status |
|---|---|---|
| Total mass | 3.81 kg | estimate (battery, chassis, pods) |
| Wheel radius / track width | 0.09 m / 0.45 m | estimate from CAD |
| Rotor positions (drone mode) | x = ±0.13 m, y = ±0.225 m, z = +0.036 m | from CAD layout |
| Motors / props / battery | V2812 925KV, 8×4 3-blade, 6S | real parts, thrust estimated |
| Max thrust per motor | ≈ 2.2 kg | estimate until thrust test |
| Hover speed | ≈ 11,200 RPM (65 % of max) | estimate |
| Transformation time | ≈ 10 s | estimate (actuator speed unknown) |

## 4. Worlds

| World | Use |
|---|---|
| `robot` | Full robot on the ground: drive, transform, fly, all sensors |
| `flight` | Robot in drone mode on the ground, free to fly (FC tests) |
| `joint_test` | Robot fixed in the air: transformation and motor checks |
| `sensor_test` | Fixed robot + three box targets: sensor checks |
| `lift_test` | Drone mode on a vertical rail: open-loop thrust tests |
| `altitude_test` | Same + temporary altitude controller |

Start: `bash launch.sh <world>` from the `car_drone_joint_test` folder (Ubuntu/WSL).

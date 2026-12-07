# Car–Drone Robot Simulation (Gazebo Harmonic)

A tracked ground robot that transforms into a quadcopter: two side pods rotate 90° outward
(driven by two linear actuators) so their four propellers become horizontal.
Runs on Ubuntu 24.04 / WSL with Gazebo Harmonic (gz sim 8).

**Team interface (topics in/out): see `INTERFACE.md`.**
**ROS 2 Jazzy (`ros2 launch car_drone_sim sim.launch.py`): see the repo root `README.md` (`../../README.md`).**

---

## 1. Folder layout

| Path | What it is |
|---|---|
| `robot_params.json` | **Every robot number in one place.** Edit this, never the `.sdf` files |
| `build.py` | Generates the model, all worlds and `flight_parameters.json` from the params |
| `launch.sh` | Starts a world: `bash launch.sh <world>` |
| `robot.py` | Every robot command (transform, wheels, drive, motors, flight, goto, logging, info, sensors) |
| `kinematics.py` | Team's skid-steer kinematic model (copy of `GP/model_2(skidsteer).py`) |
| `ground_drive.py` | Connects the kinematic model to the sim: `robot.py drive …`, odometry, calibration, plots |
| `INTERFACE.md` | Inputs/outputs for the planning, perception and localization teams |
| `flight_parameters.json` | Derived numbers (mass, thrust, hover…), written by `build.py` |
| `worlds/` | Generated worlds: `robot`, `flight`, `joint_test`, `sensor_test`, `lift_test`, `altitude_test` |
| `car_drone/` | Generated reusable model + CAD meshes |
| `plugins/` | C++ plugins (flight controller, LiDAR display fix, altitude controller) + built `.so` files |
| `results/` | Saved test results (`fc_flight/`, `ground_drive/`, `kinematics_calibration.json`) |
| `logs/` | CSV logs from `robot.py log` (flight) and `robot.py drive` (ground) |
| `COLCON_IGNORE` | tells colcon this folder is not a ROS package (the ROS package is `../car_drone_sim`) |
| `_old_worlds/` | Previous worlds kept for reference (safe to delete) |

---

## 2. How to run

Every new Ubuntu terminal first:

```
cd ~/car-drone-simulation/src/car_drone_joint_test    # wherever you cloned the repo
```

**Terminal 1** – start ONE world (press ▶ Play if paused):

```
bash launch.sh robot
```

**Terminal 2** – commands (`python3 robot.py` alone prints all of them):

```
python3 robot.py info              # mass, thrust, hover speed, transform time
python3 robot.py sensors           # list live topics
python3 robot.py sensorcheck 10    # what every sensor sees: LiDAR distances, camera, depth, IMUs, barometer, rates
python3 robot.py wheels 3 3 2      # drive forward
python3 robot.py drone             # unfold (~10 s); watch with: python3 robot.py pods
python3 robot.py car               # fold back
python3 robot.py motors info
```

**Driving through the kinematic model** (world `robot`, car mode):

```
python3 robot.py drive 0.3 0 3     # 0.3 m/s forward, no turn, 3 sim-seconds
python3 robot.py drive 0.2 0.5 4   # arc to the left
python3 robot.py drive test        # straight / spin / arc / reverse, odometry vs ground truth
python3 robot.py drive calibrate   # measures slip + effective track width, saves results/kinematics_calibration.json
python3 robot.py drive plot        # plot of the latest drive log -> results/ground_drive/
```

How `drive` works (same chain as the real robot):

```
V, W ─► world rates (estimated heading) ─► kinematics inverse() ─► vL, vR [m/s] ─► ÷ 0.09 m ─► wheel topics [rad/s]
                  ▲                                                                              │
                  └──── heading from step() ◄── wheel encoders + FC gyro ◄────────────────────────┘
```

- Durations are **simulation seconds** (correct even when Gazebo runs slower than real time).
- If a wheel would exceed 10 rad/s, both are scaled down so the turn radius is kept.
- `/car_drone/odometry` (ground truth) is only used to check the estimate, never to drive.
- Calibration in `results/kinematics_calibration.json` is used automatically; add `raw` to ignore it.

| World | Purpose | Main commands |
|---|---|---|
| `robot` | Full robot on the ground: drive + transform + fly + all sensors | `wheels`, `drive`, `drone`/`car`, then `takeoff`, `fly`, `goto`, `land` |
| `flight` | Robot already in drone mode on the ground, free to fly | `takeoff`, `fly`, `goto`, `land`, `fcstatus`, `log` |
| `apartment` | Robot (car mode, flight controller) in the furnished apartment from `../apartment_env`, start in the living room (1.2, 3.3) | `drive`, `sensorcheck`, `drone`/`car` |
| `joint_test` | Robot fixed 0.5 m in the air | `drone`/`car`, `motors`, `joints` |
| `sensor_test` | Fixed robot + three box targets | `sensors`, view images in the GUI |
| `lift_test` | Drone mode on a vertical rail, raw motor speeds | `motors below/hover/up/rpm/stop` |
| `altitude_test` | Rail + temporary altitude controller | `altitude takeoff/land/status/demo` |

**Flying** (world `flight`, or `robot` after `python3 robot.py drone`):

```
python3 robot.py takeoff 1         # arm, climb to 1 m, hover
python3 robot.py fly 5 0 0 0 2     # roll 5°, pitch 0°, yaw rate 0°/s, climb 0 m/s, for 2 s
python3 robot.py fly 0 0 30 0 3    # turn at 30°/s for 3 s
python3 robot.py goto 2 1 1.5      # fly to x=2, y=1, z=1.5 m (test position controller)
python3 robot.py land              # descend, touch down, disarm
python3 robot.py fcstatus          # live view (other terminal)
python3 robot.py log 30            # record 30 s to logs/*.csv (start it first, in another terminal)
```

View camera images: Gazebo ⋮ menu → **Image Display** → `/car_drone/d435i/image` (or `depth_image`).
View the LiDAR: ⋮ menu → **Visualize Lidar** → `/car_drone/lidar/scan`.

---

## 3. Changing robot numbers

1. Edit `robot_params.json`. Every value has a `source`; **`ESTIMATE`** means replace it with real data.
2. `python3 build.py worlds`
3. Restart Gazebo.

- **Masses:** parts are listed under `components` (link, mass, position, size). The build sums them into each link's mass, centre of gravity and inertia.
- **SolidWorks Mass Properties:** put them under `inertial_override` for `base_link`, `left_pod`, `right_pod`. They then replace the computed values.
- **Thrust:** after a thrust test, adjust `thrust_coefficient_Ct` and `loaded_speed_fraction` until `python3 build.py info` matches the measured max thrust and RPM.
- **Transformation speed:** time a full actuator stroke and set `transformation.actuator.speed_m_s` = 0.1 m / time.

---

## 4. What is modelled

| Part | Model | Source |
|---|---|---|
| Flight motors | T-Motor V2812 925KV, 6S, Gemfan 8040 3-blade, Gazebo `MulticopterMotorModel` | datasheet; thrust coefficient estimated |
| Transformation | Position control with the full actuator torque (p_gain 150, max 9.4 N·m); `robot.py` ramps the target at the actuator speed (≈10 s, sim time) and waits until both pods arrive | actuator stroke/force real, speed and lever arm estimated |
| Ground drive | 2 hidden wheels per side (track approximation), wheel-speed input | geometry estimated |
| Kinematic model + odometry | Team's skid-steer `TrackedKinematics` (inverse for commands, `step()` with encoders + gyro for odometry); calibrated in sim: effective width 0.73 m, slip 0.006 | team model; calibration from sim |
| LiDAR | RPLIDAR A1M8: 5.5 Hz, 1450 points, 0.15–12 m | datasheet |
| Depth camera | RealSense D435i: RGB-D 640×480 @ 15 Hz, 87° FOV, 0.28–10 m, + IMU | datasheet |
| Flight controller sensors | SpeedyBee F7 V3 IMU (250 Hz) + barometer (50 Hz) | board specs |
| Flight controller | INAV-like C++ plugin at 1 kHz: angle → rate PID → mixer → 4 motor speeds; climb-rate → height hold; ground idle; failsafe hover after 0.5 s without commands. Gains in `robot_params.json` → `flight_controller` | INAV structure; gains pre-tuned on a math model |
| Optical flow + rangefinder | **Not on the robot** – switched off (`enabled: false` in `robot_params.json`) | user, 3 Dec 2026 |
| Masses | Real part weights where known, estimates elsewhere | see `components` |

---

## 5. Status

| Part | Status |
|---|---|
| Model generated from one parameters file | ✅ Done |
| Real propulsion, masses, sensors, actuator-limited transformation | ✅ Done (estimates marked). Tested 3 Dec 2026: all sensor topics live, pods unfold/fold in `joint_test` and on the ground in `robot`, propellers spin |
| Ground drive with wheel-speed input | ✅ Tested earlier (now in world `robot`) |
| Skid-steer kinematic model linked (`kinematics.py` → `robot.py drive`) | ✅ 7 Dec 2026, tested headless and in the GUI on the laptop. Calibrated: straight 1.79/1.80 m, spin 135°/137°, arc 100°/103°, reverse 0.61/0.60 m. Odometry after 4.4 m: encoders + gyro 0.21 m (4.7 %), heading 0.04° off; encoders only 0.36 m (8.1 %). Plots in `results/ground_drive/` |
| Apartment world + 2 video clips (drive under coffee table, fly over corridor boxes) + report PDF (`presentation/`) | ✅ 7 Dec 2026 |
| Folding back to car mode on the ground | ✅ Fixed 7 Dec 2026 (pods stalled at 41°: controller torque too low to lift the robot; now full actuator torque) |
| ROS 2 Jazzy: colcon package, `ros2 launch`, all topics bridged | ✅ 7 Dec 2026, see repo root `README.md` |
| Ground: real-robot calibration, drive-to-point / path following, TF + cmd_vel | ⬜ Remaining (path following = planning team) |
| Flight-controller model (INAV-like stabilizer) | ✅ Built 3 Dec 2026. Tested in Gazebo: hover holds height within ~1 cm, 5° roll/pitch steps reached in < 0.5 s, yaw rate exact, lands and disarms |
| Free hover / flight / goto | ✅ `takeoff`, `fly`, `goto`, `land` (goto is a simple test controller; the real one is the Low-Level team's) |
| Real CAD masses, CoG, inertia; thrust test; 8-inch CAD propeller | ⬜ Waiting for data (mesh scaled to 8 in meanwhile) |

---

## 6. Limits to remember

- FC gains are tuned for the estimated mass/inertia; retune after real CAD data (`robot_params.json` → `flight_controller`).
- The FC uses simulator-true attitude and height (real INAV estimates them from IMU + barometer, with more noise).
- After the FC has armed once, `robot.py motors` is ignored until Gazebo restarts (the FC owns the motors).
- Odometry is simulator truth, not estimated from sensors.
- Tracks are approximated by wheels; turning slip differs from real tracks. In spin-in-place the sim robot slides sideways ~0.35 m and the turn rate is jerky, so odometry error grows mostly in turns.
- The kinematic calibration (0.73 m, 0.006) is from the sim; repeat `drive calibrate`-style tests on the real robot (measure distance/angle by hand).
- `kinematics.py` is a copy: after editing `GP/model_2(skidsteer).py`, copy it again.
- The transformation torque uses an estimated lever arm (9.4 N·m); the real mechanism geometry is unknown. Folding on the ground means lifting the whole robot — check the real actuator can do it once the lever arm is known.
- Propeller visuals spin 30× slower than the real speed; thrust uses the full speed.
- Rendering sensors (LiDAR, depth camera, flow camera) may run slower than their rate on a weak GPU.

---

## 7. Rebuilding

```
python3 build.py worlds    # after editing robot_params.json
python3 build.py plugins   # only if the C++ plugins change (needs gz-sim8 dev headers, g++)
python3 build.py info      # print the robot summary
```

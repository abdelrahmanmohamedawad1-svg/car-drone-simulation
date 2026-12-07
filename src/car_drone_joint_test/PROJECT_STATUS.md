# Car–Drone GP Simulation – Project Status & Handoff

**Last updated:** 7 Dec 2026 evening (kinematic model linked, apartment world, report PDF, pod-fold fix, both video clips recorded)
**Purpose:** a complete memory of the project so work can resume in a new session without re-explaining.
Read this first, then `README.md` (how to run) and `INTERFACE.md` (team topics).

---

## 1. The project in one paragraph

Graduation project: a **tracked ground robot that transforms into a quadcopter**. Two side pods each carry
two propellers; **two linear actuators** rotate the pods 90° outward so the props face up (servos were removed —
linear actuators only). The **Gazebo Harmonic** simulation (Ubuntu 24.04 in WSL on the user's laptop) is the
**robot body**: other teams' code sends commands in and reads sensors out through Gazebo topics, and the same
interface will later drive the real robot.

---

## 2. Who does what (agreed)

| Part | Owner | Notes |
|---|---|---|
| Simulation (robot body, sensors, FC model) | **Us (this work)** | This folder |
| Kinematic model (v, ω → wheel speeds), planning, obstacle avoidance | Planning team | Sends **left/right wheel speeds** to the sim |
| Position controller (x, y, z → roll, pitch, yaw rate, climb) | **Low-Level team**, on the Jetson | Our `robot.py goto` is only a test stand-in |
| Flight controller | Real: **SpeedyBee F7 V3 running INAV** (cannot run ArduPilot; FC can't be changed) | In sim: our **INAV-like C++ plugin** |
| Real data (masses, CoG, inertia, thrust…) | Team | Via `Team_Data_Needed.xlsx` |

- Companion computer: **Jetson** (most likely Nano). Indoors. Jetson → FC over MSP on the real robot.
- **No optical flow and no rangefinder** on the robot (switched off in params, `enabled: false`).
- **Notion (M4 Project workspace) is read-only for Claude — never edit it** ("thats for us").

---

## 3. The control chain

```
Planning team ──► left/right wheel speeds ──────────────────────────────► tracks   (ground mode)

Low-Level team position controller (Jetson)
   x,y,z target ──► roll, pitch, yaw rate, climb rate ──► FC (INAV / our model) ──► 4 motor speeds   (air mode)
```

---

## 4. Folder: `D:\University\Semester 7\GP\car_drone_joint_test`

WSL path (since 8 Dec 2026 repo layout): `/mnt/d/University/Semester 7/GP/car-drone-simulation/src/car_drone_joint_test` — alias **`gp`** cds there (run it in every new terminal).

| Path | What it is |
|---|---|
| `robot_params.json` | **Single source of every number.** Each value has a `source`; `ESTIMATE` = replace with real data. Sections: chassis, pods, rotors, propulsion, esc_stack, ground_drive, transformation, components, inertial_override, sensors, **flight_controller** (gains) |
| `build.py` | Generator. `worlds` → model + all worlds + `flight_parameters.json`; `plugins` → compiles C++ plugins (g++, pkg-config gz-sim8/gz-plugin2); `info` → summary. Env `CAR_DRONE_NO_SENSORS=1` builds without sensors (used for headless tests only) |
| `launch.sh` | `bash launch.sh <world>` (default `robot`); sets GZ_SIM_RESOURCE_PATH and GZ_SIM_SYSTEM_PLUGIN_PATH=plugins/build |
| `robot.py` | All commands (see §6) |
| `kinematics.py` | **Copy** of the team's `GP/model_2(skidsteer).py` (TrackedKinematics). Re-copy if the original changes |
| `ground_drive.py` | Links the kinematic model to the sim (`robot.py drive …`), odometry, calibration, plots |
| `INTERFACE.md` / `README.md` | Team interface / how to run |
| `plugins/flight_controller/FlightController.cc` | **INAV-like FC model** → `libcar-drone-flight-controller.so` |
| `plugins/altitude_control/`, `plugins/lidar_topic_fix/` | Older rail altitude controller; LiDAR display fix |
| `plugins/build/` | Compiled `.so` files |
| `worlds/` | Generated: `robot`, `flight`, `joint_test`, `sensor_test`, `lift_test`, `altitude_test` |
| `car_drone/` | Generated model.sdf + CAD meshes |
| `results/fc_flight/` | Flight plots, raw CSV log, pre-tune plot |
| `presentation/` | **Report for the supervisor** `Car_Drone_Simulation_Report.pdf` (12 pages, all graphs explained). Rebuild: `capture_sensors.py` (in sim, apartment + robot) → `make_figures.py` (WSL) → `make_report.py` (Windows python, reportlab) |
| `results/ground_drive/` | Drive-test plots (path, model vs encoders, v/ω, odometry error) |
| `results/kinematics_calibration.json` | Sim calibration: b_eff 0.730 m, slip 0.006 (used automatically by `drive`) |
| `logs/` | CSVs from `robot.py log` (fc_*) and `robot.py drive` (drive_*) |
| `_old_worlds/` | Old files kept for reference |

Also in `D:\University\Semester 7\GP\`: `Team_Data_Needed.xlsx` (21 items, Must/Should), `Specs\` (PDFs from Notion:
initial_component_testing, embedded_device_selection).

---

## 5. Worlds

| World | Robot state | Use |
|---|---|---|
| `robot` | Free, car mode, all sensors, FC plugin | Full demo: drive → `drone` → fly → land → `car` |
| `flight` | Free, **drone mode locked**, on ground, FC plugin | FC/flight tests (cleanest for video) |
| `joint_test` | Fixed 0.5 m in air | Transformation + motor checks |
| `sensor_test` | Fixed + three boxes | Sensor checks |
| `lift_test` | Drone mode on vertical rail | Open-loop thrust tests |
| `altitude_test` | Rail + old altitude controller | Legacy |

---

## 6. Commands (`python3 robot.py …`)

| Group | Commands |
|---|---|
| Info | `info`, `sensors`, `joints`, `pods` |
| Ground | `wheels L R [s]`, `stop`, `status` |
| **Ground (kinematic model)** | `drive V W [s]` (m/s, rad/s, sim-seconds), `drive test`, `drive calibrate`, `drive plot [csv]`; add `raw` = ignore calibration |
| Transform | `drone`, `car` (ramped at actuator speed, ~10 s) |
| Motors (raw, before FC arms) | `motors info/below/hover/up/rpm N/stop` |
| **Flight** | `takeoff [H]`, `fly R P Y C [s]` (deg, deg, deg/s, m/s), `hover [s]`, `goto X Y Z [YAW]`, `land`, `disarm`, `fcstatus`, `log S [file]` |
| Legacy | `altitude takeoff/land/status/demo` |

Typical run: Terminal 1 `gp; bash launch.sh flight` (press Play) · Terminal 2 `gp; python3 robot.py takeoff 1` …

---

## 7. Topics (full table in INTERFACE.md)

**In:** `/car_drone/left_wheel_speed`, `/car_drone/right_wheel_speed` (Double, rad/s) · `/car_drone/tilt` (Double, rad, 0 car / 1.5708 drone, ramp ≤0.157 rad/s) ·
`/car_drone/fc/command` (Double_V `[roll rad, pitch rad, yaw_rate rad/s, climb m/s]`) · `/car_drone/fc/arm` (Boolean) ·
`/car_drone/flight/motor_speed` (Actuators, LF LR RF RR — ignored once FC has armed).

**Out:** lidar `/car_drone/lidar/scan`; D435i `/car_drone/d435i/{image,depth_image,points,camera_info,imu}`; FC sensors
`/car_drone/fc/imu`, `/car_drone/fc/air_pressure`; `/car_drone/odometry` (ground truth); `/car_drone/wheel_states`;
`/car_drone/joint_states`; **`/car_drone/fc/state`** (Double_V, 50 Hz, 20 values:
`t, armed, phase, roll, pitch, yaw, p, q, r, height, vz, roll_cmd, pitch_cmd, yaw_rate_cmd, climb_cmd, height_ref, w_lf, w_lr, w_rf, w_rr`).

---

## 8. Flight controller model (built 3 Dec 2026)

- C++ gz-sim system, **1 kHz**, reads base_link pose / angular & linear velocity (simulator truth).
- Cascade like INAV: **angle P → rate PID** (D on measurement) × inertia → torques; **climb rate integrates a height
  reference → vz PI → thrust** / (cos roll · cos pitch); **mixer** = inverse 4×4 allocation `[1; y_i; −x_i; spin_i·c]`,
  saturation keeps torques, clip to idle/max.
- Phases: **0 disarmed, 1 ground idle** (10 % speed, integrators reset), **2 flying, 3 failsafe** (no command 0.5 s → level hover).
- Arms only if pods > 1.4 rad (fixed joints skipped). Height measured from arming point.
- Writes motor speeds via `components::Actuators` only after first arm (raw `motors` works before that).
- Gains in `robot_params.json → flight_controller`: k_angle 4, kp_rp 18, ki_rp 6, kd_rp 0.3, kp_y 8, ki_y 2,
  kp_z 1.5, kp_vz 4, ki_vz 2, max angle 30°, max rate 220°/s, max yaw 90°/s, max climb 2 m/s, idle 0.10.
- Gains pre-tuned on a Python math model (`fc_pretune_steps.png`): robust to inertia +40 %, lag ×1.5, thrust −20 %.

**`goto` (test position controller):** P on position (0.8) → velocity cap 0.5 m/s → velocity P (1.6) → tilt cap 12°,
z P 1.0 (cap 0.5 m/s), yaw P 1.5. Uses odometry with **sim-time stamps** (works at any real-time factor).

---

## 9. Robot numbers (current, mostly estimates)

Mass 3.81 kg · drone-mode inertia ≈ 0.093 / 0.045 / 0.129 kg·m² · rotors x ±0.13 (CoG x 0.0088), y ±0.225 ·
motor constant 6.877e-6, moment constant 0.0174 · max 17,044 RPM (1784.85 rad/s), 2.23 kg thrust each ·
hover ≈ 11,100 RPM (65 %) · T/W 2.35 · transform ≈ 10 s, 9.4 N·m max · 6S, V2812 925KV, Gemfan 8040 3-blade.

---

## 10. Test results

**Headless Gazebo (Claude's container), full flight log `results/fc_flight/gazebo_flight_log.csv`:**
hover ±3 mm · roll/pitch 10° step 90 % in 0.42 / 0.40 s (settles ~9.8°) · yaw 45°/s exact, 90 % in 0.23 s ·
climb 0.5 m/s with ~10 cm overshoot · goto ~23 m home → within 7 cm · goto (3,2,1.5) → (3.00,1.99,1.50) · lands + disarms.

**On the user's laptop (3 Dec, `flight` world, RTF ≈ 45 %):** build OK · takeoff 1 m ✅ · yaw 45°/s exact ✅ ·
roll 5° → 4.8° ✅ · goto 0 0 1 back home ✅ · ("failsafe hover" between commands is normal).

Earlier: driving ✅, pods unfold/fold in `joint_test` and on ground ✅, all sensor topics live ✅, props spin ✅.

**Apartment world + video clips (7 Dec evening, user's laptop + headless):**
- Clip 1 (ground, under the coffee table): `place 4.9 3.3 -90 && drive 0.2 0 8` → (4.90, 1.69), odometry error 1 cm.
- Clip 2 (fly over corridor boxes): `place 4.6 5.2 0 && drone && takeoff 1.3 && goto 7.4 5.2 1.3 && land && car` → arrived (7.39, 5.20, 1.30), landed (7.48, 5.19), ~0.5 m over the boxes. Log `logs/clip2_flight.csv`.
- **Both clips recorded by the user** → `C:\Users\Excellent Store\Videos\Screen Recordings\Screen Recording 2026-12-07 *.mp4` (latest 21:16).
- Report: `presentation/Car_Drone_Simulation_Report.pdf` (12 pages, LiDAR plots, calibration, apartment) — final.
- **Pod-fold bug fixed:** on the ground, `car` stalled at ~40–41°. Cause: JointPositionController p_gain 12 → torque only 12 × error (8.6 N·m at 41°), not enough to lift the 3.8 kg robot off its chassis while folding. Fix: p_gain 150, d_gain 2 (full 9.4 N·m beyond ~3.6° error) + `tilt()` in robot.py closed-loop on sim time (keeps commanding until both pods are within 3°, WARNING after 20 sim-s). **User confirmed it folds fully now.**

**ROS 2 Jazzy package (7 Dec 2026 night):** `src/car_drone_sim` (ament_cmake) + repo-root `setup_workspace.sh` → `~/car_drone_ws` (src is a symlink; CMake records project path in `share/car_drone_sim/project_dir.txt`, override `CAR_DRONE_DIR`). `ros2 launch car_drone_sim sim.launch.py world:=… gui:= paused:= bridge:= cameras:=` starts gz sim + parameter_bridge (`config/bridge.yaml` + /clock) + `fc_bridge.py` (Double_V ↔ Float64MultiArray, not supported by ros_gz_bridge). Tested headless: all topics, LiDAR/clock/FC state/joints in ROS, drove 0.53 m from ROS wheel topics. Docs: repo root `README.md`. **Repo layout (8 Dec):** `GP/car-drone-simulation/` = colcon workspace; `src/` holds `car_drone_sim`, `car_drone_joint_test`, `apartment_env` (last two have COLCON_IGNORE); `.gitignore` skips build/install/log, keeps `plugins/build/*.so`. Next: TF/URDF, cmd_vel node with kinematics.py, ROS services for drone/car/takeoff.

**Known issues:** ~13 cm height sag when goto starts tilting · sharp yaw steps briefly saturate motors ·
~0.1–0.2° steady attitude offset · RTF ≈ 45 % on the laptop (cameras/LiDAR) — `fly … s` durations are wall-clock
seconds, so moves are shorter at low RTF.

**Kinematic model linked (7 Dec 2026, headless Gazebo in the user's WSL, `robot` world with sensors):**
`kinematics.py` = copy of `GP/model_2(skidsteer).py` (user's TrackedKinematics). `ground_drive.py` + `robot.py drive`:
v, ω → world rates with the *estimated* heading → `inverse()` → ÷ 0.09 m → saturate at 10 rad/s (ratio kept) → wheel topics at 20 Hz;
odometry `step()` from wheel_states (avg front/rear × r) with/without FC gyro; ground truth only for comparison; durations in sim time.
- Uncalibrated (b 0.45, no slip): straight perfect; spin asked 137° got 79°; arc asked 103° got 74°. Odometry end error: encoders 1.14 m (27 %), encoders+gyro 0.11 m (2.6 %).
- `drive calibrate` (user's `slip_from_straight_run`, `effective_width_from_spin`): slip 0.006, **b_eff 0.730 m** (1.62× geometric) → `results/kinematics_calibration.json`.
- Calibrated: spin 120°/137°, arc 106°/103°, straight/reverse exact. Odometry end error: encoders 0.26 m (5.8 %), encoders+gyro 0.13 m (3.0 %).
- **On the user's laptop (7 Dec, GUI, calibrated), `logs/drive_test_20261207_183737.csv`:** straight 1.79/1.80 m, spin 135°/137°, arc 100°/103°, reverse 0.61/0.60 m. Odometry end error after 4.43 m: encoders 0.36 m (8.1 %, heading +3.6°), **encoders+gyro 0.21 m (4.7 %, heading +0.04°)**. ✅ matches headless.
- Finding: the sim robot drifts sideways during spin-in-place (0.2–0.36 m) and turn rate is jerky (stick-slip of the hidden wheels) — model assumes no lateral motion, so position error grows in turns. Plots `results/ground_drive/`.

---

## 11. Next steps

**Ground drive – remaining:**
- Real-robot calibration (straight run distance + spin angle by hand → user's two functions → replace 0.73 m / 0.006 in `results/kinematics_calibration.json`).
- Ground "go to X, Y" / path following (planning team: planner + obstacle avoidance on top of `drive`).
- Indoor world (rooms/obstacles) for LiDAR + planner tests.
- Better track model (sideways slide in spins, stick-slip turning).
- ROS 2 bridge; real wheel radius / track width / gear limit from `Team_Data_Needed.xlsx`.
- Small bug in the team's file example: comment says "heading 0" but `step()` already turned the robot to 86°, so the sideways-request rejection shows 0.014 m/s.

**Before the discussion:**
1. ✅ Videos recorded (2 clips in the apartment, see §10). Optional: edit/trim them.
2. ✅ Report PDF done (`presentation/`). Slides still optional.
3. Optional: no-sensor `flight` world variant for smoother video if RTF too low.

**After the discussion:**
4. Real data: user fills `Team_Data_Needed.xlsx` → update `robot_params.json` (SolidWorks mass properties go in
   `inertial_override`; thrust test → tune `thrust_coefficient_Ct` and `loaded_speed_fraction` until `build.py info` matches;
   actuator stroke time → `transformation.actuator.speed_m_s` = 0.1 m / time) → rebuild → retune FC gains on math model →
   verify in Gazebo with the same test sequence → new plots.
5. Hand interface to the Low-Level team (real position controller).
6. Indoor test world: **environment built 7 Dec** in `src/apartment_env`; **`bash launch.sh apartment`** = apartment + robot with FC (generated by build.py, start pose `APARTMENT_START`, launch.sh adds `../apartment_env` to the resource path). Tested: sensors match layout, drive OK. Flying there tested ✅ (clip 2). What's left (its README): raised-surface landing (FC ground detection h < 0.03 m from arming point), scenarios, maps, Fuel models. 7. ROS 2 bridge. 8. FC on noisy IMU/baro estimates instead of truth.

---

## 12. Working notes (for Claude)

- Edit files on the device by staging (`device_stage_files` → mtime) then `device_commit_files` with `expectedMtimeMs`.
  `device_bash` paths: `$HOME/mnt/GP/car_drone_joint_test`. `rm` is blocked → `mv` to `_old_worlds/`.
- Run `python3 build.py worlds` on the device after param/build changes (never with `CAR_DRONE_NO_SENSORS` there).
  The **user** must run `python3 build.py plugins` in WSL after any C++ change.
- Headless testing in the container: OSRF gz-sim8 packages, Python bindings need `/usr/bin/python3.12`;
  env `GZ_SIM_RESOURCE_PATH`, `GZ_SIM_SYSTEM_PLUGIN_PATH`, unique `GZ_PARTITION`, `GZ_IP=127.0.0.1`; build worlds with
  `CAR_DRONE_NO_SENSORS=1`. `gz sim -s -r worlds/flight.sdf` then run robot.py commands.
- Tilt control history: velocity modes failed with joint limits; final = JointPositionController p150 d2 (was p12 d1 → stalled at 41° folding on the ground), cmd_max 9.4 + closed-loop sim-time ramp in robot.py. On 7 Dec evening my headless sims were refused while the user tested themselves — let them test.
- User's .bashrc had a ROS Humble source line causing errors (suggested commenting out).
- Headless testing in the **user's WSL** works too (7 Dec): Ubuntu-24.04 has gz 8.10 + python bindings; from Git Bash use `MSYS_NO_PATHCONV=1 wsl.exe -d Ubuntu-24.04 -- bash <script>` (inline `bash -c` gets mangled). Run `gz sim -s -r --headless-rendering worlds/robot.sdf` with `GZ_PARTITION=claude_drive GZ_IP=127.0.0.1` (sensors work headless; no rebuild needed). Stop it by PID afterwards.
- User prefers step-by-step instructions, one command at a time, clean formatting.

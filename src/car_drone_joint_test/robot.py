#!/usr/bin/env python3
"""Car-drone robot commands. Run while Gazebo is running (bash launch.sh <world>).

GENERAL
  python3 robot.py info               robot summary: mass, thrust, hover, transform time
  python3 robot.py sensors            list the robot's live topics
  python3 robot.py sensorcheck [s]    listen s seconds (default 4): what LiDAR, cameras, IMUs, barometer see
  python3 robot.py place X Y [YAW]    teleport the robot (car mode) to x, y [m], heading YAW [deg]
  python3 robot.py joints             live tilt/propeller joint states (raw)
  python3 robot.py pods               live left/right pod angles in degrees (0 = car, 90 = drone)

TRANSFORMATION   worlds: joint_test, sensor_test, robot
  python3 robot.py drone              pods unfold 90 deg (takes ~10 s, like the linear actuators)
  python3 robot.py car                pods fold back

GROUND DRIVE     world: robot (keep car mode)
  python3 robot.py wheels L R [s]     left/right wheel speed in rad/s (default 2 s)
  python3 robot.py wheels stop
  python3 robot.py wheels status      live pose and wheel speeds

GROUND DRIVE THROUGH THE KINEMATIC MODEL (kinematics.py)   world: robot (keep car mode)
  python3 robot.py drive V W [s]      body speed V m/s, turn rate W rad/s (+ = left) for s sim-seconds (default 3)
  python3 robot.py drive test         straight / spin / arc / reverse; model odometry vs ground truth
  python3 robot.py drive calibrate    straight run + spin -> slip and effective track width (saved)
  python3 robot.py drive plot [csv]   plot the latest (or given) drive log to results/ground_drive/
  (add 'raw' after drive/test to ignore the saved calibration)

MOTORS (open loop, all four the same)   worlds: lift_test, robot, joint_test
  python3 robot.py motors info
  python3 robot.py motors below|hover|up [s]
  python3 robot.py motors rpm RPM [s]
  python3 robot.py motors stop
  (In 'robot' there is no flight controller yet: unfold first, and expect it to tip over.)

FLIGHT (INAV-like FC model)   worlds: flight (starts unfolded), robot (unfold first)
  python3 robot.py takeoff [H]        arm, climb to H m (default 1.0) and hover
  python3 robot.py fly R P Y C [s]    roll deg, pitch deg, yaw rate deg/s, climb m/s for s seconds (default 2)
  python3 robot.py hover [s]          level hover (all zeros)
  python3 robot.py goto X Y Z [YAW]   fly to a point (m, from where the robot started; YAW in deg)
  python3 robot.py land               descend, touch down, disarm
  python3 robot.py disarm             motors off immediately
  python3 robot.py fcstatus           live tilt, height, motor speeds
  python3 robot.py log S [file.csv]   record the FC state for S seconds (for plots)

ALTITUDE CONTROLLER (vertical guide) world: altitude_test
  python3 robot.py altitude takeoff [H]     climb to H m (0.1-1.7) and hold
  python3 robot.py altitude land
  python3 robot.py altitude status
  python3 robot.py altitude demo [H] [S]    climb, hold S sim-seconds, land
"""
import json
import math
import os
import sys
import threading
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parent
try:
    WHEEL_MAX = json.loads((ROOT / "flight_parameters.json").read_text())["max_wheel_speed_rad_s"]
except Exception:
    WHEEL_MAX = 10.0  # rad/s


def fail(msg):
    raise SystemExit(msg)


def gz():
    """Import Gazebo transport lazily so 'motors info' works without it."""
    from gz.transport13 import Node
    return Node


def connect(node, topics, hint):
    """Advertise {topic: type} and wait until Gazebo subscribes."""
    pubs = {t: node.advertise(t, ty) for t, ty in topics.items()}
    deadline = time.monotonic() + 8
    while not all(p.has_connections() for p in pubs.values()):
        if time.monotonic() > deadline:
            fail("No subscriber found. " + hint)
        time.sleep(0.05)
    return pubs


def number(text, what):
    try:
        value = float(text)
    except ValueError:
        fail(f"{what} must be a number, got '{text}'.")
    if not math.isfinite(value):
        fail(f"{what} must be finite.")
    return value


# ---------------- transformation ----------------
def tilt(mode):
    """Move both pods to car (0) or drone (90 deg), ramping the target at the actuator speed."""
    from gz.msgs10.double_pb2 import Double
    from gz.msgs10.model_pb2 import Model
    try:
        speed = json.loads((ROOT / "flight_parameters.json").read_text())["tilt_speed_rad_s"]
    except Exception:
        speed = 0.157
    target = 0.0 if mode == "car" else math.pi / 2
    node = gz()()
    state = {"L": None, "R": None, "t": None}

    def on_states(msg):
        for j in msg.joint:
            if j.name == "left_tilt_joint":
                state["L"] = j.axis1.position
            elif j.name == "right_tilt_joint":
                state["R"] = j.axis1.position
        stamp = msg.header.stamp.sec + msg.header.stamp.nsec * 1e-9
        if stamp > 0:
            state["t"] = stamp

    def now():
        """Simulation time (so the ramp follows the actuator speed even when Gazebo runs slower than real time)."""
        return state["t"] if state["t"] is not None else time.monotonic()

    node.subscribe(Model, "/car_drone/joint_states", on_states)
    pub = connect(node, {"/car_drone/tilt": Double},
                  "Start a world with tilt joints, e.g. bash launch.sh robot")["/car_drone/tilt"]
    deadline = time.monotonic() + 3
    while state["L"] is None and time.monotonic() < deadline:
        time.sleep(0.05)
    start = state["L"] if state["L"] is not None else (math.pi / 2 - target)
    duration = abs(target - start) / speed
    print(f"Moving pods to {mode} over ~{duration:.0f} s of simulation time "
          f"(actuator speed {math.degrees(speed):.1f} deg/s). Ctrl+C stops them where they are.", flush=True)
    t0 = now()
    setpoint = start
    try:
        # 1) ramp the target at the actuator speed (simulation time)
        while True:
            frac = 1.0 if duration < 1e-6 else min(1.0, (now() - t0) / duration)
            setpoint = start + (target - start) * frac
            pub.publish(Double(data=setpoint))
            if frac >= 1.0:
                break
            time.sleep(0.05)
        # 2) keep commanding the target until BOTH pods are really there (or give up after 20 sim-s)
        tol = math.radians(3)
        t_hold, last_print = now(), 0.0
        while True:
            pub.publish(Double(data=target))
            l, r = state["L"], state["R"]
            if l is not None and abs(l - target) < tol and (r is None or abs(r - target) < tol):
                break
            if now() - t_hold > 20:
                print(f"WARNING: pods did not reach {mode}: left {math.degrees(l or 0):.1f} deg, "
                      f"right {math.degrees(r or 0):.1f} deg. The actuators (full 9.4 N·m) cannot push further: "
                      "on the ground the pods must lift the whole robot when folding. Check the robot is "
                      "disarmed and on flat ground; if it still stalls, the actuator force or lever arm "
                      "(robot_params.json -> transformation) is too small for this mass.", flush=True)
                return
            if time.monotonic() - last_print > 2:
                print(f"  waiting for pods: left {math.degrees(l or 0):.1f} deg, right {math.degrees(r or 0):.1f} deg",
                      flush=True)
                last_print = time.monotonic()
            time.sleep(0.1)
        for _ in range(5):
            pub.publish(Double(data=target))
            time.sleep(0.1)
        print(f"Done: {mode} mode (left {math.degrees(state['L']):.1f} deg, "
              f"right {math.degrees(state['R'] if state['R'] is not None else state['L']):.1f} deg)", flush=True)
    except KeyboardInterrupt:
        for _ in range(3):
            pub.publish(Double(data=setpoint))
            time.sleep(0.05)
        print(f"\nStopped at {math.degrees(setpoint):.0f} deg.")


def pods():
    from gz.msgs10.model_pb2 import Model
    latest = {}

    def on_states(msg):
        for j in msg.joint:
            if j.name.endswith("_tilt_joint"):
                latest[j.name] = (j.axis1.position, j.axis1.velocity)

    node = gz()()
    node.subscribe(Model, "/car_drone/joint_states", on_states)
    print("Ctrl+C to stop. Angles in degrees (0 = car, 90 = drone).")
    try:
        while True:
            time.sleep(0.5)
            if not latest:
                print("waiting for /car_drone/joint_states (world with tilt joints running?) ...")
                continue
            l = latest.get("left_tilt_joint", (float("nan"), 0))
            r = latest.get("right_tilt_joint", (float("nan"), 0))
            print(f"left {math.degrees(l[0]):6.1f} deg ({math.degrees(l[1]):+5.1f} deg/s)   "
                  f"right {math.degrees(r[0]):6.1f} deg ({math.degrees(r[1]):+5.1f} deg/s)")
    except KeyboardInterrupt:
        pass


def sensorcheck(args):
    """Listen to every sensor for a few seconds and print what each one sees."""
    import struct
    from gz.msgs10.fluid_pressure_pb2 import FluidPressure
    from gz.msgs10.image_pb2 import Image
    from gz.msgs10.imu_pb2 import IMU
    from gz.msgs10.laserscan_pb2 import LaserScan
    from gz.msgs10.odometry_pb2 import Odometry
    from gz.msgs10.pointcloud_packed_pb2 import PointCloudPacked
    seconds = number(args[0], "Duration") if args else 4.0
    topics = {"/car_drone/lidar/scan": LaserScan, "/car_drone/d435i/image": Image,
              "/car_drone/d435i/depth_image": Image, "/car_drone/d435i/points": PointCloudPacked,
              "/car_drone/d435i/imu": IMU, "/car_drone/fc/imu": IMU,
              "/car_drone/fc/air_pressure": FluidPressure, "/car_drone/odometry": Odometry}
    last, count, stamps = {}, {t: 0 for t in topics}, {t: [] for t in topics}

    def make_cb(t):
        def cb(m):
            last[t] = m
            count[t] += 1
            if m.header.stamp.sec or m.header.stamp.nsec:
                stamps[t].append(m.header.stamp.sec + m.header.stamp.nsec * 1e-9)
        return cb

    node = gz()()
    for t, ty in topics.items():
        node.subscribe(ty, t, make_cb(t))
    print(f"Listening {seconds:g} s to {len(topics)} sensor topics ...", flush=True)
    time.sleep(seconds)

    def rate(t):
        s = sorted(set(stamps[t]))
        if len(s) > 2 and s[-1] > s[0]:
            return f"{(len(s) - 1) / (s[-1] - s[0]):5.1f} Hz (sim time)   [{count[t]} msgs, {len(s)} stamps]"
        return f"{count[t] / seconds:5.1f} msgs/s (wall clock, no stamps)"

    def status(t):
        return "OK " if t in last else "NO DATA"

    print()
    o = last.get("/car_drone/odometry")
    if o:
        yaw = math.degrees(math.atan2(2 * (o.pose.orientation.w * o.pose.orientation.z),
                                      1 - 2 * o.pose.orientation.z ** 2))
        print(f"Robot pose (ground truth): x {o.pose.position.x:.2f}  y {o.pose.position.y:.2f}  "
              f"z {o.pose.position.z:.2f} m  yaw {yaw:.0f} deg\n")

    t = "/car_drone/lidar/scan"
    print(f"[{status(t)}] LiDAR          {rate(t)}")
    if t in last:
        m = last[t]
        r = list(m.ranges)
        valid = [(i, x) for i, x in enumerate(r) if m.range_min <= x <= m.range_max and math.isfinite(x)]
        print(f"        {len(r)} beams, {len(valid)} hit something ({m.range_min:.2f}-{m.range_max:.0f} m)")
        if valid:
            i, d = min(valid, key=lambda p: p[1])
            print(f"        nearest {d:.2f} m at {math.degrees(m.angle_min + i * m.angle_step):+.0f} deg (0 = front, + = left)")
        for name, ang in (("front", 0), ("left", 90), ("back", 180), ("right", -90)):
            a = math.radians(ang)
            if a < m.angle_min:
                a += 2 * math.pi
            if a > m.angle_max:
                a -= 2 * math.pi
            i = int(round((a - m.angle_min) / m.angle_step))
            near = [x for x in r[max(0, i - 3):i + 4] if math.isfinite(x) and x >= m.range_min]
            print(f"        {name:5s} {min(near):5.2f} m" if near and min(near) <= m.range_max else f"        {name:5s}  none")

    t = "/car_drone/d435i/image"
    print(f"[{status(t)}] Camera RGB     {rate(t)}")
    if t in last:
        m = last[t]
        data = m.data
        step = max(1, len(data) // 30000)
        sample = data[::step]
        print(f"        {m.width}x{m.height}, mean brightness {sum(sample) / max(1, len(sample)):.0f}/255 "
              f"(0 = black, would mean nothing is lit)")

    t = "/car_drone/d435i/depth_image"
    print(f"[{status(t)}] Camera depth   {rate(t)}")
    if t in last:
        m = last[t]
        w, h = m.width, m.height
        vals = struct.unpack(f"<{w * h}f", m.data[:4 * w * h])
        good = [x for x in vals[::50] if math.isfinite(x) and x > 0]
        centre = [vals[(h // 2 + dy) * w + w // 2 + dx] for dy in range(-2, 3) for dx in range(-2, 3)]
        centre = [x for x in centre if math.isfinite(x) and x > 0]
        print(f"        {w}x{h}, {100 * len(good) / max(1, len(vals[::50])):.0f}% pixels with depth, "
              f"range {min(good, default=0):.2f}-{max(good, default=0):.2f} m")
        print(f"        centre of image: {sum(centre) / len(centre):.2f} m" if centre else "        centre: no depth")

    t = "/car_drone/d435i/points"
    print(f"[{status(t)}] Point cloud    {rate(t)}")
    if t in last:
        m = last[t]
        print(f"        {m.width * m.height} points")

    for t, label in (("/car_drone/d435i/imu", "Camera IMU    "), ("/car_drone/fc/imu", "FC IMU        ")):
        print(f"[{status(t)}] {label} {rate(t)}")
        if t in last:
            a, g = last[t].linear_acceleration, last[t].angular_velocity
            print(f"        accel {a.x:+.2f} {a.y:+.2f} {a.z:+.2f} m/s^2 (|a| {math.sqrt(a.x**2 + a.y**2 + a.z**2):.2f}, "
                  f"standing still = 9.81)   gyro {g.x:+.3f} {g.y:+.3f} {g.z:+.3f} rad/s")

    t = "/car_drone/fc/air_pressure"
    print(f"[{status(t)}] Barometer      {rate(t)}")
    if t in last:
        p = last[t].pressure
        print(f"        {p:.1f} Pa  (~{44330 * (1 - (p / 101325) ** 0.1903):.1f} m above sea level)")
    missing = [t for t in topics if t not in last]
    print("\nAll sensors OK." if not missing else f"\nNo data from: {', '.join(missing)}  (is the world playing?)")


def place(args):
    """Teleport the robot (car mode, on the floor) to x, y, yaw - e.g. to start a test in the apartment."""
    import subprocess
    if len(args) not in (2, 3):
        fail("Use: python3 robot.py place X Y [YAW_deg]")
    x, y = number(args[0], "X"), number(args[1], "Y")
    yaw = math.radians(number(args[2], "Yaw")) if len(args) == 3 else 0.0
    out = subprocess.run(["gz", "service", "-l"], capture_output=True, text=True).stdout
    svc = [s for s in out.split() if s.startswith("/world/") and s.endswith("/set_pose")]
    if not svc:
        fail("No running world found. Start one first, e.g. bash launch.sh apartment")
    req = (f'name: "car_drone", position: {{x: {x}, y: {y}, z: 0.13}}, '
           f'orientation: {{x: 0, y: 0, z: {math.sin(yaw / 2)}, w: {math.cos(yaw / 2)}}}')
    r = subprocess.run(["gz", "service", "-s", svc[0], "--reqtype", "gz.msgs.Pose", "--reptype", "gz.msgs.Boolean",
                        "--timeout", "5000", "--req", req], capture_output=True, text=True)
    if "true" not in r.stdout:
        fail(f"Could not move the robot: {r.stdout.strip()} {r.stderr.strip()}")
    print(f"Robot placed at x {x:.2f}, y {y:.2f}, heading {math.degrees(yaw):.0f} deg.")


def joints():
    os.execvp("gz", ["gz", "topic", "-e", "-t", "/car_drone/joint_states"])


# ---------------- ground drive ----------------
def wheels(args):
    if not args:
        fail("Use: python3 robot.py wheels L R [seconds] | stop | status")
    if args[0] == "status":
        return wheels_status()
    if args[0] == "stop":
        left = right = 0.0
        seconds = 0.3
    else:
        if len(args) not in (2, 3):
            fail("Use: python3 robot.py wheels LEFT RIGHT [seconds]   (rad/s)")
        left, right = number(args[0], "Left speed"), number(args[1], "Right speed")
        seconds = number(args[2], "Duration") if len(args) == 3 else 2.0
        if abs(left) > WHEEL_MAX or abs(right) > WHEEL_MAX:
            fail(f"Wheel speeds must be within +/-{WHEEL_MAX:g} rad/s.")
        if not 0 < seconds <= 60:
            fail("Duration must be between 0 and 60 seconds.")
    from gz.msgs10.double_pb2 import Double
    node = gz()()
    pubs = connect(node, {"/car_drone/left_wheel_speed": Double,
                          "/car_drone/right_wheel_speed": Double},
                   "Start: bash launch.sh robot and press Play.")
    pl, pr = pubs["/car_drone/left_wheel_speed"], pubs["/car_drone/right_wheel_speed"]

    def send(a, b):
        pl.publish(Double(data=a))
        pr.publish(Double(data=b))

    try:
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            send(left, right)
            time.sleep(0.05)
    except KeyboardInterrupt:
        pass
    finally:
        for _ in range(5):
            send(0.0, 0.0)
            time.sleep(0.1)
    print(f"Wheels: left={left:+.2f} rad/s, right={right:+.2f} rad/s for {seconds:g} s, then stopped.")


def wheels_status():
    from gz.msgs10.model_pb2 import Model
    from gz.msgs10.odometry_pb2 import Odometry
    latest = {"odom": None, "wheels": {}}

    def on_odom(msg):
        latest["odom"] = msg

    def on_wheels(msg):
        latest["wheels"] = {j.name: j.axis1.velocity for j in msg.joint}

    node = gz()()
    node.subscribe(Odometry, "/car_drone/odometry", on_odom)
    node.subscribe(Model, "/car_drone/wheel_states", on_wheels)
    print("Ctrl+C to stop. x,y m | yaw deg | v m/s | w rad/s | wheels rad/s")
    try:
        while True:
            time.sleep(0.5)
            o = latest["odom"]
            if o is None:
                print("waiting for /car_drone/odometry (is the robot world running?) ...")
                continue
            p, q = o.pose.position, o.pose.orientation
            yaw = math.degrees(math.atan2(2 * (q.w * q.z + q.x * q.y),
                                          1 - 2 * (q.y * q.y + q.z * q.z)))
            w = latest["wheels"]
            print(f"x={p.x:+.3f} y={p.y:+.3f} yaw={yaw:+7.2f} | "
                  f"v={o.twist.linear.x:+.3f} w={o.twist.angular.z:+.3f} | "
                  f"L={w.get('left_front_drive_joint', 0):+.2f} "
                  f"R={w.get('right_front_drive_joint', 0):+.2f}")
    except KeyboardInterrupt:
        pass


def drive_cmd(args):
    """Ground drive through the team's kinematic model (see ground_drive.py)."""
    import ground_drive as gd
    use_calib = "raw" not in args
    args = [a for a in args if a != "raw"]
    usage = "Use: python3 robot.py drive V W [seconds] | test | calibrate | plot [file.csv]   (add 'raw' = no calibration)"
    if not args:
        fail(usage)
    if args[0] == "test":
        return gd.test(use_calib)
    if args[0] == "calibrate":
        return gd.calibrate()
    if args[0] == "plot":
        return gd.plot(args[1] if len(args) > 1 else None)
    if len(args) not in (2, 3):
        fail(usage)
    v, w = number(args[0], "V"), number(args[1], "W")
    seconds = number(args[2], "Duration") if len(args) == 3 else 3.0
    if not 0 < seconds <= 120:
        fail("Duration must be between 0 and 120 seconds.")
    gd.drive(v, w, seconds, use_calib)


# ---------------- open-loop motors ----------------
def motors(args):
    params = json.loads((ROOT / "flight_parameters.json").read_text())
    usage = "Use: python3 robot.py motors info | below|hover|up|stop [s] | rpm RPM [s]"
    if not args:
        fail(usage)
    mode, vals = args[0], args[1:]
    if mode == "info":
        print(f"Model mass: {params['mass_kg']:.2f} kg")
        print(f"Thrust coefficient: {params['motor_constant_N_per_rad_s_squared']} N/(rad/s)^2")
        print(f"Estimated hover: {params['hover_rpm']:.0f} RPM per propeller")
        print("Guided lift only; hover is open-loop force balance, not altitude hold.")
        return
    if mode == "rpm":
        if len(vals) not in (1, 2):
            fail("Use: python3 robot.py motors rpm RPM [seconds]")
        speed = number(vals[0], "RPM") * 2 * math.pi / 60
        duration = number(vals[1], "Duration") if len(vals) == 2 else 2.0
    elif mode in ("below", "hover", "up", "stop"):
        if len(vals) > 1:
            fail(usage)
        speed = params["hover_rad_s"] * {"below": .9, "hover": 1, "up": 1.05, "stop": 0}[mode]
        duration = number(vals[0], "Duration") if vals else 2.0
    else:
        fail(usage)
    if not 0 <= speed <= params["max_rad_s"]:
        fail(f"RPM must be 0 to {params['max_rad_s'] * 60 / (2 * math.pi):.0f}")
    if not 0 < duration <= 10:
        fail("Duration must be greater than 0 and at most 10 seconds")

    from gz.msgs10.actuators_pb2 import Actuators
    node = gz()()
    topic = params["control_topic"]
    pub = connect(node, {topic: Actuators}, "Launch lift_test or robot and press Play.")[topic]
    time.sleep(0.3)
    msg, zero = Actuators(), Actuators()
    msg.velocity.extend([speed] * 4)
    zero.velocity.extend([0.0] * 4)
    thrust = 4 * params["motor_constant_N_per_rad_s_squared"] * speed ** 2
    print(f"Commanding {speed * 60 / (2 * math.pi):.0f} RPM per rotor; "
          f"estimated total thrust {thrust:.2f} N.")
    try:
        end = time.monotonic() + duration
        while time.monotonic() < end:
            pub.publish(msg)
            time.sleep(0.05)
    except KeyboardInterrupt:
        pass
    finally:
        for _ in range(6):
            pub.publish(zero)
            time.sleep(0.05)
    print("Motors stopped.")


# ---------------- flight (INAV-like FC model) ----------------
FC_FIELDS = ["t", "armed", "phase", "roll", "pitch", "yaw", "p", "q", "r", "height", "vz",
             "roll_cmd", "pitch_cmd", "yaw_rate_cmd", "climb_cmd", "height_ref", "w_lf", "w_lr", "w_rf", "w_rr"]
FC_PHASES = {0: "disarmed", 1: "on ground (idle)", 2: "flying", 3: "failsafe hover (no commands)"}


class FCLink:
    """Talks to the FC model: arm, commands, state (and odometry for goto)."""

    def __init__(self, need_odom=False):
        from gz.msgs10.boolean_pb2 import Boolean
        from gz.msgs10.double_v_pb2 import Double_V
        self.Boolean, self.Double_V = Boolean, Double_V
        self.node = gz()()
        self.state = None
        self.odom = None
        self.node.subscribe(Double_V, "/car_drone/fc/state", self._on_state)
        if need_odom:
            from gz.msgs10.odometry_pb2 import Odometry
            self.node.subscribe(Odometry, "/car_drone/odometry", self._on_odom)
        pubs = connect(self.node, {"/car_drone/fc/command": Double_V, "/car_drone/fc/arm": Boolean},
                       "Start: bash launch.sh flight (or robot) and press Play.")
        self.cmd_pub, self.arm_pub = pubs["/car_drone/fc/command"], pubs["/car_drone/fc/arm"]
        deadline = time.monotonic() + 8
        while self.state is None and time.monotonic() < deadline:
            time.sleep(0.05)
        if self.state is None:
            fail("No /car_drone/fc/state. Is the flight controller plugin built? (python3 build.py plugins)")

    def _on_state(self, msg):
        if len(msg.data) >= len(FC_FIELDS):
            self.state = dict(zip(FC_FIELDS, msg.data))

    def _on_odom(self, msg):
        p, q = msg.pose.position, msg.pose.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        stamp = msg.header.stamp.sec + msg.header.stamp.nsec * 1e-9  # sim time: correct at any real-time factor
        self.odom = (p.x, p.y, p.z, yaw, stamp if stamp > 0 else time.monotonic())

    def arm(self, on=True):
        for _ in range(5):
            self.arm_pub.publish(self.Boolean(data=on))
            time.sleep(0.05)

    def send(self, roll=0.0, pitch=0.0, yaw_rate=0.0, climb=0.0):
        m = self.Double_V()
        m.data.extend([roll, pitch, yaw_rate, climb])
        self.cmd_pub.publish(m)

    def hold(self, seconds, *cmd):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            self.send(*cmd)
            time.sleep(0.05)

    def phase(self):
        return int(self.state["phase"])


def fc_print(st):
    print(f"{FC_PHASES.get(int(st['phase']), '?'):28s} height {st['height']:+.2f} m  vz {st['vz']:+.2f}  "
          f"roll {math.degrees(st['roll']):+5.1f}°  pitch {math.degrees(st['pitch']):+5.1f}°  "
          f"yaw rate {math.degrees(st['r']):+6.1f}°/s  motors {st['w_lf']*60/(2*math.pi):5.0f} "
          f"{st['w_lr']*60/(2*math.pi):5.0f} {st['w_rf']*60/(2*math.pi):5.0f} {st['w_rr']*60/(2*math.pi):5.0f} RPM",
          flush=True)


def takeoff(args):
    target = number(args[0], "Height") if args else 1.0
    if not 0.2 <= target <= 5:
        fail("Takeoff height must be 0.2-5 m.")
    fc = FCLink()
    if fc.phase() == 0:
        fc.arm(True)
        time.sleep(0.5)
        if fc.phase() == 0:
            fail("Did not arm. In the 'robot' world, unfold first: python3 robot.py drone")
    print(f"Taking off to {target:.1f} m ...")
    deadline = time.monotonic() + 30
    last = 0
    try:
        while time.monotonic() < deadline:
            h = fc.state["height"]
            if h >= target - 0.02:
                break
            fc.send(climb=min(0.6, max(0.15, 1.0 * (target - h))))
            if time.monotonic() - last > 1:
                fc_print(fc.state)
                last = time.monotonic()
            time.sleep(0.05)
        fc.hold(2.0)
        fc_print(fc.state)
        print("Hovering. The FC keeps hovering when no commands arrive. Next: fly / goto / land")
    except KeyboardInterrupt:
        fc.hold(0.5)
        print("\nStopped climbing; hovering.")


def fly(args):
    if len(args) not in (4, 5):
        fail("Use: python3 robot.py fly ROLL_deg PITCH_deg YAWRATE_deg_s CLIMB_m_s [seconds]")
    r, p_, y, c = (number(a, n) for a, n in zip(args[:4], ("Roll", "Pitch", "Yaw rate", "Climb")))
    seconds = number(args[4], "Duration") if len(args) == 5 else 2.0
    if abs(r) > 30 or abs(p_) > 30 or abs(y) > 90 or abs(c) > 2 or not 0 < seconds <= 60:
        fail("Limits: |roll|,|pitch| <= 30 deg, |yaw rate| <= 90 deg/s, |climb| <= 2 m/s, 0 < s <= 60.")
    fc = FCLink()
    if fc.phase() not in (2, 3):
        fail("Not flying. Take off first: python3 robot.py takeoff 1")
    print(f"Flying: roll {r:+.0f}°, pitch {p_:+.0f}°, yaw rate {y:+.0f}°/s, climb {c:+.1f} m/s for {seconds:g} s")
    end = time.monotonic() + seconds
    last = 0
    try:
        while time.monotonic() < end:
            fc.send(math.radians(r), math.radians(p_), math.radians(y), c)
            if time.monotonic() - last > 0.5:
                fc_print(fc.state)
                last = time.monotonic()
            time.sleep(0.05)
    except KeyboardInterrupt:
        pass
    fc.hold(0.5)
    print("Back to level hover.")


def hover(args):
    seconds = number(args[0], "Duration") if args else 3.0
    fc = FCLink()
    fc.hold(seconds)
    fc_print(fc.state)


def land(args):
    fc = FCLink()
    if fc.phase() == 0:
        print("Already disarmed.")
        return
    print("Landing ...")
    deadline = time.monotonic() + 60
    last = 0
    while time.monotonic() < deadline:
        h = fc.state["height"]
        if fc.phase() == 1:
            break
        fc.send(climb=-0.4 if h > 0.4 else -0.2)
        if time.monotonic() - last > 1:
            fc_print(fc.state)
            last = time.monotonic()
        time.sleep(0.05)
    fc.hold(1.0, 0, 0, 0, -0.2)
    fc.arm(False)
    print("Landed and disarmed.")


def disarm(args):
    fc = FCLink()
    fc.arm(False)
    print("Disarmed (motors off).")


def fcstatus(args):
    from gz.msgs10.double_v_pb2 import Double_V
    latest = [None]

    def cb(msg):
        if len(msg.data) >= len(FC_FIELDS):
            latest[0] = dict(zip(FC_FIELDS, msg.data))

    node = gz()()
    node.subscribe(Double_V, "/car_drone/fc/state", cb)
    print("Ctrl+C to stop.")
    try:
        while True:
            time.sleep(0.5)
            if latest[0] is None:
                print("waiting for /car_drone/fc/state (flight or robot world running?) ...")
            else:
                fc_print(latest[0])
    except KeyboardInterrupt:
        pass


def log(args):
    import csv
    import signal
    from gz.msgs10.double_v_pb2 import Double_V
    from gz.msgs10.odometry_pb2 import Odometry
    seconds = number(args[0], "Duration") if args else 20.0
    path = Path(args[1]) if len(args) > 1 else ROOT / "logs" / time.strftime("fc_%Y%m%d_%H%M%S.csv")
    path.parent.mkdir(exist_ok=True)
    rows, pos = [], [float("nan")] * 3

    def on_odom(m):
        pos[:] = [m.pose.position.x, m.pose.position.y, m.pose.position.z]

    node = gz()()
    node.subscribe(Odometry, "/car_drone/odometry", on_odom)
    node.subscribe(Double_V, "/car_drone/fc/state", lambda m: rows.append(list(m.data)[:len(FC_FIELDS)] + pos))
    signal.signal(signal.SIGTERM, lambda *a: (_ for _ in ()).throw(KeyboardInterrupt))
    print(f"Recording {seconds:g} s to {path} - run your flight commands in another terminal now.", flush=True)
    try:
        time.sleep(seconds)
    except KeyboardInterrupt:
        pass
    with open(path, "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(FC_FIELDS + ["x", "y", "z"])
        w.writerows(rows)
    print(f"Saved {len(rows)} samples to {path}")


def goto(args):
    """Simple position controller (test/demo stand-in for the Low-Level team's controller).
    Uses simulator odometry for x, y and the FC height for z."""
    if len(args) not in (3, 4):
        fail("Use: python3 robot.py goto X Y Z [YAW_deg]   (m, relative to where the robot started)")
    tx, ty, tz = (number(a, n) for a, n in zip(args[:3], "XYZ"))
    tyaw = math.radians(number(args[3], "Yaw")) if len(args) == 4 else None
    if not 0.3 <= tz <= 5:
        fail("Z must be 0.3-5 m.")
    KP_POS, V_MAX, KV, TILT_MAX, KZ, CLIMB_MAX, KYAW = 0.8, 0.5, 1.6, math.radians(12), 1.0, 0.5, 1.5
    fc = FCLink(need_odom=True)
    deadline = time.monotonic() + 5
    while fc.odom is None and time.monotonic() < deadline:
        time.sleep(0.05)
    if fc.odom is None:
        fail("No /car_drone/odometry.")
    if fc.phase() not in (2, 3):
        print("Not flying yet - taking off first.")
        takeoff([str(min(tz, 1.0))])
    if tyaw is None:
        tyaw = fc.odom[3]
    print(f"Going to x={tx:.2f} y={ty:.2f} z={tz:.2f} m, yaw {math.degrees(tyaw):.0f}°  (Ctrl+C = stop and hover)")
    prev = None
    vel = [0.0, 0.0]
    settled_since = None
    last = 0
    end = time.monotonic() + 90
    try:
        while time.monotonic() < end:
            x, y, _, yaw, stamp = fc.odom
            if prev is not None and stamp > prev[2]:
                dtv = stamp - prev[2]
                vel = [0.7 * vel[0] + 0.3 * (x - prev[0]) / dtv, 0.7 * vel[1] + 0.3 * (y - prev[1]) / dtv]
            prev = (x, y, stamp)
            ex, ey = tx - x, ty - y
            vdx, vdy = KP_POS * ex, KP_POS * ey
            n = math.hypot(vdx, vdy)
            if n > V_MAX:
                vdx, vdy = vdx * V_MAX / n, vdy * V_MAX / n
            ax, ay = KV * (vdx - vel[0]), KV * (vdy - vel[1])
            a_fwd = ax * math.cos(yaw) + ay * math.sin(yaw)
            a_left = -ax * math.sin(yaw) + ay * math.cos(yaw)
            pitch = max(-TILT_MAX, min(TILT_MAX, math.atan2(a_fwd, 9.81)))
            roll = max(-TILT_MAX, min(TILT_MAX, -math.atan2(a_left, 9.81)))
            h = fc.state["height"]
            climb = max(-CLIMB_MAX, min(CLIMB_MAX, KZ * (tz - h)))
            eyaw = math.atan2(math.sin(tyaw - yaw), math.cos(tyaw - yaw))
            yaw_rate = max(-1.0, min(1.0, KYAW * eyaw))
            fc.send(roll, pitch, yaw_rate, climb)
            dist = math.sqrt(ex * ex + ey * ey + (tz - h) ** 2)
            if time.monotonic() - last > 1:
                print(f"x {x:+.2f}  y {y:+.2f}  z {h:+.2f}  | distance {dist:.2f} m  speed {math.hypot(*vel):.2f} m/s",
                      flush=True)
                last = time.monotonic()
            if dist < 0.1 and math.hypot(*vel) < 0.1 and abs(eyaw) < 0.1:
                settled_since = settled_since or time.monotonic()
                if time.monotonic() - settled_since > 1.0:
                    break
            else:
                settled_since = None
            time.sleep(0.05)
        print(f"Arrived: x {fc.odom[0]:+.2f}  y {fc.odom[1]:+.2f}  z {fc.state['height']:+.2f} m. Hovering.")
    except KeyboardInterrupt:
        print("\nStopped; hovering.")
    fc.hold(0.5)


# ---------------- altitude controller ----------------
PHASES = {0: "grounded / motors off", 1: "climbing / changing height",
          2: "holding altitude", 3: "landing"}


def altitude(args):
    usage = "Use: python3 robot.py altitude takeoff [H] | land | status | demo [H] [S]"
    if not args or args[0] not in ("takeoff", "land", "status", "demo"):
        fail(usage)
    cmd, vals = args[0], args[1:]
    if cmd in ("land", "status") and vals:
        fail(f"'{cmd}' takes no numbers.")
    if cmd == "takeoff" and len(vals) > 1:
        fail("Use demo H S for a timed hold followed by landing.")
    if len(vals) > 2:
        fail(usage)
    height = number(vals[0], "Height") if vals else 1.0
    hold = number(vals[1], "Hold time") if len(vals) > 1 else 8.0
    if cmd in ("takeoff", "demo") and not .1 <= height <= 1.7:
        fail("Height must be between 0.1 and 1.7 m above the starting position.")
    if cmd == "demo" and not 1 <= hold <= 120:
        fail("Hold time must be 1 to 120 simulation seconds.")

    from gz.msgs10.double_pb2 import Double
    from gz.msgs10.double_v_pb2 import Double_V
    node = gz()()
    lock = threading.Lock()
    latest = [None]

    def receive(m):
        if len(m.data) == 7:
            with lock:
                latest[0] = list(m.data)

    def snapshot():
        with lock:
            return None if latest[0] is None else latest[0][:]

    node.subscribe(Double_V, "/car_drone/altitude/state", receive)
    pub = node.advertise("/car_drone/altitude/target", Double)

    def send(target):
        deadline = time.monotonic() + 8
        while not pub.has_connections():
            if time.monotonic() > deadline:
                fail("No altitude controller found. Launch altitude_test first.")
            time.sleep(0.05)
        for _ in range(4):
            pub.publish(Double(data=target))
            time.sleep(0.1)

    def show(s):
        _, actual, target, _, vel, rpm, phase = s
        print(f"{PHASES.get(int(phase), 'unknown')}: height={actual:.2f} m, target={target:.2f} m, "
              f"vertical speed={vel:+.2f} m/s, RPM={rpm:.0f}", flush=True)

    try:
        if cmd == "takeoff":
            send(height)
            print(f"Target {height:.2f} m set; the controller keeps holding. Land: python3 robot.py altitude land")
        elif cmd == "land":
            send(0)
            print("Controlled descent requested. Motors stop at the guide bottom.")
        elif cmd == "status":
            deadline = time.monotonic() + 10
            while snapshot() is None:
                if time.monotonic() > deadline:
                    fail("No state received. Start altitude_test and press Play.")
                time.sleep(0.1)
            while True:
                show(snapshot())
                time.sleep(1)
        else:
            send(height)
            print(f"Demo: climb to {height:.2f} m, hold {hold:g} sim-seconds, then land.", flush=True)
            deadline, hold_start, landing, last = time.monotonic() + 240, None, False, 0
            while time.monotonic() < deadline:
                s = snapshot()
                if s is None:
                    time.sleep(0.1)
                    continue
                stamp, actual, target, _, _, _, phase = s
                if time.monotonic() - last > 1:
                    show(s)
                    last = time.monotonic()
                if not landing:
                    if int(phase) == 2 and abs(target - height) < .001 and hold_start is None:
                        hold_start = stamp
                    if hold_start is not None and stamp - hold_start >= hold:
                        send(0)
                        landing = True
                elif int(phase) == 0 and actual < .015:
                    print("Demo complete: back at the starting height, motors off.")
                    break
                time.sleep(0.1)
            else:
                send(0)
                fail("Demo timed out; landing requested. Keep Gazebo playing and check status.")
    except KeyboardInterrupt:
        if cmd == "demo":
            send(0)
            print("\nLanding requested. Leave Gazebo running to finish the descent.")


def main():
    if len(sys.argv) < 2 or sys.argv[1] in ("-h", "--help", "help"):
        print(__doc__)
        return
    cmd, rest = sys.argv[1], sys.argv[2:]
    if cmd in ("car", "drone"):
        tilt(cmd)
    elif cmd == "info":
        import subprocess
        subprocess.run([sys.executable, str(ROOT / "build.py"), "info"], check=False)
    elif cmd == "sensors":
        import subprocess
        out = subprocess.run(["gz", "topic", "-l"], capture_output=True, text=True).stdout
        topics = [t for t in out.split() if t.startswith("/car_drone")]
        print("\n".join(topics) if topics else "No /car_drone topics. Is Gazebo running and playing?")
    elif cmd == "sensorcheck":
        sensorcheck(rest)
    elif cmd == "place":
        place(rest)
    elif cmd == "joints":
        joints()
    elif cmd == "pods":
        pods()
    elif cmd == "wheels":
        wheels(rest)
    elif cmd == "drive":
        drive_cmd(rest)
    elif cmd == "motors":
        motors(rest)
    elif cmd == "altitude":
        altitude(rest)
    elif cmd in ("takeoff", "fly", "hover", "land", "disarm", "fcstatus", "log", "goto"):
        {"takeoff": takeoff, "fly": fly, "hover": hover, "land": land, "disarm": disarm,
         "fcstatus": fcstatus, "log": log, "goto": goto}[cmd](rest)
    else:
        fail(f"Unknown command '{cmd}'.\n" + __doc__)


if __name__ == "__main__":
    main()

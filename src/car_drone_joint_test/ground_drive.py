#!/usr/bin/env python3
"""Ground drive through the team's skid-steer kinematic model (kinematics.py).

Chain (same as on the real robot):
    v, omega (body)  ->  x_dot, y_dot, theta_dot (world, using the ESTIMATED heading)
                     ->  TrackedKinematics.inverse()  ->  vL, vR  (m/s)
                     ->  / wheel radius               ->  wL, wR  (rad/s)  ->  /car_drone/{left,right}_wheel_speed

Odometry (what the real robot has): TrackedKinematics.step() fed with
    wheel encoders (/car_drone/wheel_states, rad/s x radius) and
    gyro yaw rate (/car_drone/fc/imu).
/car_drone/odometry (simulator ground truth) is used only to check the estimate.

Used by robot.py:  drive V W [s] | drive test | drive calibrate | drive plot [file]
"""
import csv
import json
import math
import threading
import time
from pathlib import Path

from kinematics import (TrackedKinematics, effective_width_from_spin,
                        slip_from_straight_run, wrap_angle)

ROOT = Path(__file__).resolve().parent
CALIB = ROOT / "results" / "kinematics_calibration.json"
FP = json.loads((ROOT / "flight_parameters.json").read_text())
R_WHEEL = FP["wheel_radius_m"]
WIDTH = FP["track_width_m"]
W_MAX = FP["max_wheel_speed_rad_s"]

LOG_FIELDS = ["t", "v_cmd", "w_cmd", "wL_cmd", "wR_cmd", "wL_meas", "wR_meas", "gyro_z",
              "x_trk", "y_trk", "th_trk", "x_gyr", "y_gyr", "th_gyr",
              "x_true", "y_true", "th_true", "v_true", "w_true"]


def load_model_params(use_calibration=True):
    """Track width and slip: calibrated values if saved, else geometry with zero slip."""
    if use_calibration and CALIB.exists():
        c = json.loads(CALIB.read_text())
        return c["track_width_eff_m"], c["slip_left"], c["slip_right"], "calibrated (" + CALIB.name + ")"
    return WIDTH, 0.0, 0.0, "geometry, no slip"


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


class GroundLink:
    """Publishes wheel speeds; runs the odometry estimators on encoder + gyro data."""

    def __init__(self, width, slip_l, slip_r):
        from gz.transport13 import Node
        from gz.msgs10.double_pb2 import Double
        from gz.msgs10.imu_pb2 import IMU
        from gz.msgs10.model_pb2 import Model
        from gz.msgs10.odometry_pb2 import Odometry
        self.Double = Double
        self.lock = threading.Lock()
        self.width, self.slip_l, self.slip_r = width, slip_l, slip_r
        self.trk = TrackedKinematics(width, slip_l, slip_r)   # encoders only
        self.gyr = TrackedKinematics(width, slip_l, slip_r)   # encoders + gyro heading
        self.cmd = TrackedKinematics(width, slip_l, slip_r)   # used for inverse()
        self.wl = self.wr = 0.0
        self.gyro_z = None
        self.sim_t = None
        self.truth = None          # x, y, yaw, v, w, stamp
        self.truth_yaw_unwrapped = None
        self._prev_t = None
        self.started = False
        self.node = Node()
        self.node.subscribe(Odometry, "/car_drone/odometry", self._on_odom)
        self.node.subscribe(IMU, "/car_drone/fc/imu", self._on_imu)
        self.node.subscribe(Model, "/car_drone/wheel_states", self._on_wheels)
        self.pl = self.node.advertise("/car_drone/left_wheel_speed", Double)
        self.pr = self.node.advertise("/car_drone/right_wheel_speed", Double)
        deadline = time.monotonic() + 8
        while not (self.pl.has_connections() and self.pr.has_connections()):
            if time.monotonic() > deadline:
                raise SystemExit("No wheel-speed subscriber. Start: bash launch.sh robot and press Play.")
            time.sleep(0.05)
        deadline = time.monotonic() + 8
        while self.truth is None or self.sim_t is None:
            if time.monotonic() > deadline:
                raise SystemExit("No /car_drone/odometry or /car_drone/wheel_states. Is the robot world playing?")
            time.sleep(0.05)
        if self.gyro_z is None:
            print("Warning: no /car_drone/fc/imu yet - gyro-aided odometry will use track heading.")
        self.reset_estimate()

    # ---- callbacks (Gazebo transport thread) ----
    def _on_odom(self, m):
        p, q = m.pose.position, m.pose.orientation
        yaw = yaw_of(q)
        stamp = m.header.stamp.sec + m.header.stamp.nsec * 1e-9
        with self.lock:
            if self.truth_yaw_unwrapped is None:
                self.truth_yaw_unwrapped = yaw
            else:
                self.truth_yaw_unwrapped += wrap_angle(yaw - self.truth[2])
            self.truth = (p.x, p.y, yaw, m.twist.linear.x, m.twist.angular.z, stamp)

    def _on_imu(self, m):
        with self.lock:
            self.gyro_z = m.angular_velocity.z

    def _on_wheels(self, m):
        v = {j.name: j.axis1.velocity for j in m.joint}
        wl = 0.5 * (v.get("left_front_drive_joint", 0.0) + v.get("left_rear_drive_joint", 0.0))
        wr = 0.5 * (v.get("right_front_drive_joint", 0.0) + v.get("right_rear_drive_joint", 0.0))
        t = m.header.stamp.sec + m.header.stamp.nsec * 1e-9
        with self.lock:
            self.wl, self.wr = wl, wr
            if t <= 0 and self.truth is not None:
                t = self.truth[5]
            if self._prev_t is not None and t < self._prev_t - 0.5:
                self.clock_jumps = getattr(self, "clock_jumps", 0) + 1   # time went backwards: 2 sims?
            if self.started and self._prev_t is not None and t > self._prev_t:
                dt = t - self._prev_t
                vl, vr = wl * R_WHEEL, wr * R_WHEEL          # encoder rad/s -> track m/s
                self.trk.step(vl, vr, dt)
                self.gyr.step(vl, vr, dt, yaw_rate=self.gyro_z)
            self._prev_t = t
            self.sim_t = t

    # ---- helpers ----
    def reset_estimate(self):
        """Start both estimates at the true pose (on the real robot: the known start pose)."""
        with self.lock:
            x, y, yaw = self.truth[:3]
            for k in (self.trk, self.gyr):
                k.x, k.y, k.theta = x, y, yaw
            self.started = True

    def now(self):
        with self.lock:
            return self.sim_t

    def send_rad(self, wl, wr):
        self.pl.publish(self.Double(data=wl))
        self.pr.publish(self.Double(data=wr))

    def command(self, v, w):
        """Body twist -> world rates (estimated heading) -> model inverse -> wheel rad/s (saturated)."""
        with self.lock:
            theta = self.gyr.theta
        self.cmd.theta = theta
        vl, vr = self.cmd.inverse(v * math.cos(theta), v * math.sin(theta), w)
        wl, wr = vl / R_WHEEL, vr / R_WHEEL
        scale = max(1.0, abs(wl) / W_MAX, abs(wr) / W_MAX)   # keep the turn radius when saturating
        wl, wr = wl / scale, wr / scale
        self.send_rad(wl, wr)
        return wl, wr

    def row(self, v, w, wl_cmd, wr_cmd):
        with self.lock:
            t = self.truth
            return [self.sim_t, v, w, wl_cmd, wr_cmd, self.wl, self.wr,
                    self.gyro_z if self.gyro_z is not None else float("nan"),
                    self.trk.x, self.trk.y, self.trk.theta, self.gyr.x, self.gyr.y, self.gyr.theta,
                    t[0], t[1], t[2], t[3], t[4]]

    def stop(self):
        for _ in range(5):
            self.send_rad(0.0, 0.0)
            time.sleep(0.1)


def check_single_sim(link):
    if getattr(link, "clock_jumps", 0):
        print(f"\n!! WARNING: the simulation clock jumped backwards {link.clock_jumps} times.\n"
              "!! Two Gazebo worlds are probably running at the same time (e.g. 'robot' and the apartment),\n"
              "!! so commands and sensor data are mixed. Close ALL Gazebo windows / terminals running gz sim\n"
              "!! (or run: pkill -f 'gz sim'), start ONE world, and try again.", flush=True)


def run_segments(link, segments, rows, verbose=True):
    """segments: list of (v m/s, w rad/s, sim seconds). Commands at 20 Hz, times in sim seconds."""
    time.sleep(0.5)
    check_single_sim(link)
    for v, w, secs in segments:
        t0 = link.now()
        last_print = 0.0
        if verbose:
            print(f"  v={v:+.2f} m/s  w={w:+.2f} rad/s  for {secs:g} s (sim time)", flush=True)
        while link.now() - t0 < secs:
            wl, wr = link.command(v, w)
            rows.append(link.row(v, w, wl, wr))
            if verbose and time.monotonic() - last_print > 1.0:
                r = rows[-1]
                print(f"    cmd L {wl:+5.2f} R {wr:+5.2f} rad/s | est x {r[11]:+.2f} y {r[12]:+.2f} "
                      f"th {math.degrees(r[13]):+6.1f} | true x {r[14]:+.2f} y {r[15]:+.2f} "
                      f"th {math.degrees(r[16]):+6.1f}", flush=True)
                last_print = time.monotonic()
            time.sleep(0.05)
    link.stop()
    time.sleep(0.5)                       # let the robot settle, keep integrating
    rows.append(link.row(0.0, 0.0, 0.0, 0.0))
    check_single_sim(link)


def save_log(rows, name):
    path = ROOT / "logs" / time.strftime(f"{name}_%Y%m%d_%H%M%S.csv")
    path.parent.mkdir(exist_ok=True)
    with open(path, "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(LOG_FIELDS)
        w.writerows(rows)
    return path


def summary(rows):
    r0, r = rows[0], rows[-1]
    dist = 0.0
    for a, b in zip(rows, rows[1:]):
        dist += math.hypot(b[14] - a[14], b[15] - a[15])
    e_trk = math.hypot(r[8] - r[14], r[9] - r[15])
    e_gyr = math.hypot(r[11] - r[14], r[12] - r[15])
    print("\nResult (estimate vs simulator ground truth):")
    print(f"  true end pose      x {r[14]:+.3f}  y {r[15]:+.3f}  th {math.degrees(r[16]):+7.2f} deg"
          f"   (travelled {dist:.2f} m)")
    print(f"  encoders only      x {r[8]:+.3f}  y {r[9]:+.3f}  th {math.degrees(r[10]):+7.2f} deg"
          f"   error {e_trk:.3f} m, {math.degrees(wrap_angle(r[10] - r[16])):+.2f} deg")
    print(f"  encoders + gyro    x {r[11]:+.3f}  y {r[12]:+.3f}  th {math.degrees(r[13]):+7.2f} deg"
          f"   error {e_gyr:.3f} m, {math.degrees(wrap_angle(r[13] - r[16])):+.2f} deg")
    if dist > 0.05:
        print(f"  position error / distance: encoders {100 * e_trk / dist:.1f} %,  "
              f"encoders+gyro {100 * e_gyr / dist:.1f} %")


def check_limits(v, w, width):
    for name, val in (("V", v), ("W", w)):
        if not math.isfinite(val):
            raise SystemExit(f"{name} must be finite.")
    vmax = W_MAX * R_WHEEL
    if abs(v) > vmax:
        raise SystemExit(f"|V| must be <= {vmax:.2f} m/s (wheel limit {W_MAX:g} rad/s x radius {R_WHEEL} m).")


# ---------------- commands ----------------
def drive(v, w, secs, use_calib=True):
    width, sl, sr, src = load_model_params(use_calib)
    check_limits(v, w, width)
    print(f"Kinematic model: track width {width:.3f} m, slip L {sl:.3f} R {sr:.3f} ({src}); "
          f"wheel radius {R_WHEEL} m, limit {W_MAX:g} rad/s")
    link = GroundLink(width, sl, sr)
    rows = []
    try:
        run_segments(link, [(v, w, secs)], rows)
    except KeyboardInterrupt:
        link.stop()
    summary(rows)
    print(f"Log: {save_log(rows, 'drive')}")


def test(use_calib=True):
    """Fixed sequence: straight, spin in place, arc, reverse. Compares odometry with truth."""
    width, sl, sr, src = load_model_params(use_calib)
    print(f"Kinematic model: track width {width:.3f} m, slip L {sl:.3f} R {sr:.3f} ({src})")
    segments = [(0.3, 0.0, 6.0),            # straight 1.8 m
                (0.0, 0.6, 4.0),            # spin in place ~137 deg
                (0.25, 0.3, 6.0),           # left arc, radius 0.83 m
                (-0.2, 0.0, 3.0)]           # reverse
    link = GroundLink(width, sl, sr)
    rows = []
    try:
        run_segments(link, segments, rows)
    except KeyboardInterrupt:
        link.stop()
    summary(rows)
    print(f"Log: {save_log(rows, 'drive_test')}\nPlot it: python3 robot.py drive plot")


def calibrate():
    """Calibration after Mandow et al., with the functions in kinematics.py.
    In the sim the 'tape measure' is ground truth; on the real robot measure distance/angle by hand."""
    link = GroundLink(WIDTH, 0.0, 0.0)
    v_s, t_s = 0.3, 8.0
    print(f"1) Straight run: both tracks {v_s} m/s ({v_s / R_WHEEL:.2f} rad/s) for {t_s:g} s (sim time)")
    x0, y0 = link.truth[:2]
    t0 = link.now()
    while link.now() - t0 < t_s:
        link.send_rad(v_s / R_WHEEL, v_s / R_WHEEL)
        time.sleep(0.05)
    t_real = link.now() - t0
    d = math.hypot(link.truth[0] - x0, link.truth[1] - y0)   # measured at the stop command
    link.stop()
    time.sleep(1.0)
    slip = slip_from_straight_run(d, v_s, t_real)
    print(f"   distance {d:.3f} m in {t_real:.2f} s -> slip {slip:.3f}")

    v_p, t_p = 0.2, 8.0
    print(f"2) Spin in place: vL = -{v_p}, vR = +{v_p} m/s for {t_p:g} s (sim time)")
    with link.lock:
        yaw0 = link.truth_yaw_unwrapped
    t0 = link.now()
    while link.now() - t0 < t_p:
        link.send_rad(-v_p / R_WHEEL, v_p / R_WHEEL)
        time.sleep(0.05)
    t_real = link.now() - t0
    with link.lock:
        dyaw = link.truth_yaw_unwrapped - yaw0
    link.stop()
    time.sleep(1.0)
    b_eff = effective_width_from_spin(dyaw, v_p, t_real)
    print(f"   heading change {math.degrees(dyaw):.1f} deg in {t_real:.2f} s -> effective width {b_eff:.3f} m "
          f"(geometric {WIDTH} m, ratio {b_eff / WIDTH:.2f})")

    slip = min(max(slip, 0.0), 0.95)
    CALIB.parent.mkdir(exist_ok=True)
    CALIB.write_text(json.dumps({
        "track_width_eff_m": b_eff, "slip_left": slip, "slip_right": slip,
        "straight_run": {"v_cmd_m_s": v_s, "duration_s": t_real, "distance_m": d},
        "spin": {"v_cmd_m_s": v_p, "heading_change_deg": math.degrees(dyaw)},
        "note": "From robot.py drive calibrate in Gazebo. Replace with real-robot test values.",
        "date": time.strftime("%Y-%m-%d %H:%M")}, indent=2))
    print(f"Saved {CALIB}. 'drive' and 'drive test' now use these values (add 'raw' to ignore them).")


def plot(path=None):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    if path is None:
        logs = sorted((ROOT / "logs").glob("drive*.csv"), key=lambda p: p.stat().st_mtime)
        if not logs:
            raise SystemExit("No drive logs in logs/. Run: python3 robot.py drive test")
        path = logs[-1]
    path = Path(path)
    with open(path) as f:
        rd = csv.DictReader(f)
        data = {k: [] for k in rd.fieldnames}
        for row in rd:
            for k in data:
                data[k].append(float(row[k]))
    t0 = data["t"][0]
    t = [x - t0 for x in data["t"]]
    fig, ax = plt.subplots(2, 2, figsize=(12, 9))
    a = ax[0][0]
    a.plot(data["x_true"], data["y_true"], "k-", lw=2, label="ground truth")
    a.plot(data["x_trk"], data["y_trk"], "--", label="model odometry: encoders")
    a.plot(data["x_gyr"], data["y_gyr"], "-.", label="model odometry: encoders + gyro")
    a.set_aspect("equal", adjustable="datalim")
    a.set_xlabel("x [m]"); a.set_ylabel("y [m]"); a.set_title("Path"); a.legend(); a.grid(True)
    a = ax[0][1]
    a.plot(t, data["wL_cmd"], "C0-", label="left cmd (model)")
    a.plot(t, data["wL_meas"], "C0:", label="left encoder")
    a.plot(t, data["wR_cmd"], "C1-", label="right cmd (model)")
    a.plot(t, data["wR_meas"], "C1:", label="right encoder")
    a.set_xlabel("t [s]"); a.set_ylabel("wheel speed [rad/s]"); a.set_title("Model output vs encoders")
    a.legend(); a.grid(True)
    a = ax[1][0]
    a.plot(t, data["v_cmd"], "C0-", label="v cmd [m/s]")
    a.plot(t, data["v_true"], "C0:", label="v true [m/s]")
    a.plot(t, data["w_cmd"], "C1-", label="w cmd [rad/s]")
    a.plot(t, data["w_true"], "C1:", label="w true [rad/s]")
    a.plot(t, data["gyro_z"], "C2-", lw=0.5, alpha=0.6, label="gyro z [rad/s]")
    a.set_xlabel("t [s]"); a.set_title("Commanded vs actual body speed"); a.legend(); a.grid(True)
    a = ax[1][1]
    e_trk = [math.hypot(xa - xb, ya - yb) for xa, ya, xb, yb in
             zip(data["x_trk"], data["y_trk"], data["x_true"], data["y_true"])]
    e_gyr = [math.hypot(xa - xb, ya - yb) for xa, ya, xb, yb in
             zip(data["x_gyr"], data["y_gyr"], data["x_true"], data["y_true"])]
    a.plot(t, e_trk, "--", label="encoders")
    a.plot(t, e_gyr, "-.", label="encoders + gyro")
    a.set_xlabel("t [s]"); a.set_ylabel("position error [m]"); a.set_title("Odometry error vs ground truth")
    a.legend(); a.grid(True)
    fig.suptitle(f"Skid-steer kinematic model in Gazebo - {path.name}")
    fig.tight_layout()
    out = ROOT / "results" / "ground_drive" / (path.stem + ".png")
    out.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(out, dpi=110)
    print(f"Saved {out}")

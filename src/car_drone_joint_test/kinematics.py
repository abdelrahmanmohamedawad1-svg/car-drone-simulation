"""
Tracked (skid-steer) robot kinematics with odometry, calibration, and gyro-aided heading.

Literature references
---------------------
[1] Siegwart, R., Nourbakhsh, I. R., & Scaramuzza, D. (2011).
    Introduction to Autonomous Mobile Robots (2nd ed.). MIT Press.
    -- Differential-drive (unicycle) kinematics and odometry integration.

[2] Mandow, A., Martinez, J. L., Morales, J., Blanco, J. L., Garcia-Cerezo, A.,
    & Gonzalez, J. (2007). Experimental kinematics for wheeled skid-steer mobile
    robots. IEEE/RSJ IROS 2007.
    -- Empirical skid-steer kinematics, effective track width, and slip estimation.

[3] Martinez, J. L., Mandow, A., Morales, J., Pedraza, S., & Garcia-Cerezo, A. (2005).
    Approximating kinematics for tracked mobile robots.
    The International Journal of Robotics Research, 24(10).
    -- Kinematic approximation for tracked vehicles, including ICR-based turning.

[4] Wong, J. Y. (2008). Theory of Ground Vehicles (4th ed.). Wiley.
    -- Ground-vehicle steering and track-soil interaction (terramechanics background).

Note: verify citation details (year, pages, venue) against the original sources
before using them in a publication.

Model
-----
World frame: x, y. Body frame: x forward, y left. theta counter-clockwise (rad).
Track speeds vL, vR are the linear speeds of the track centre lines (m/s).

Body twist (from tracks, with slip s_L, s_R and effective width b):
    v     = 0.5 * ((1 - s_L) vL + (1 - s_R) vR)                    [1]
    omega = ((1 - s_R) vR - (1 - s_L) vL) / b                      [2]

World-frame pose rates (non-holonomic: no body lateral velocity):
    x_dot     = v cos(theta)
    y_dot     = v sin(theta)
    theta_dot = omega                                              [3]

Inverse: world rates -> body twist -> track speeds (slip compensated).
"""

import math
from dataclasses import dataclass


def wrap_angle(a: float) -> float:
    """Wrap angle to [-pi, pi)."""
    return (a + math.pi) % (2 * math.pi) - math.pi


@dataclass
class TrackedKinematics:
    track_width: float          # m, effective track width b (use calibrated b_eff)
    slip_left: float = 0.0      # longitudinal slip ratio in [0, 1)
    slip_right: float = 0.0
    x: float = 0.0
    y: float = 0.0
    theta: float = 0.0
    lateral_tol: float = 1e-3   # m/s, max allowed body lateral velocity in inverse()

    def __post_init__(self):
        if self.track_width <= 0:
            raise ValueError("track_width must be > 0")
        for s in (self.slip_left, self.slip_right):
            if not 0.0 <= s < 1.0:
                raise ValueError("slip ratios must be in [0, 1)")

    # ---------- forward: track speeds -> pose rates ----------
    def _body_twist(self, v_left: float, v_right: float) -> tuple[float, float]:
        """Track speeds -> body twist (v, omega). Eqs. [1], [2]."""
        vl = (1.0 - self.slip_left) * v_left
        vr = (1.0 - self.slip_right) * v_right
        v = 0.5 * (vl + vr)
        omega = (vr - vl) / self.track_width
        return v, omega

    def forward(self, v_left: float, v_right: float) -> tuple[float, float, float]:
        """
        Track speeds (vL, vR) -> world-frame pose rates (x_dot, y_dot, theta_dot).
        Uses the current heading self.theta. Eq. [3].
        """
        v, omega = self._body_twist(v_left, v_right)
        return v * math.cos(self.theta), v * math.sin(self.theta), omega

    # ---------- inverse: pose rates -> track speeds ----------
    def inverse(self, x_dot: float, y_dot: float, theta_dot: float) -> tuple[float, float]:
        """
        World-frame pose rates (x_dot, y_dot, theta_dot) -> track speeds (vL, vR),
        slip compensated. Raises ValueError if the requested motion has a body
        lateral component above lateral_tol (the skid-steer cannot do it).
        """
        c, s = math.cos(self.theta), math.sin(self.theta)
        v = c * x_dot + s * y_dot          # body forward velocity
        lateral = -s * x_dot + c * y_dot   # body lateral velocity (should be ~0)
        if abs(lateral) > self.lateral_tol:
            raise ValueError(
                f"Requested body lateral velocity {lateral:.4f} m/s is not "
                "achievable by a skid-steer vehicle")
        omega = theta_dot
        vl_eff = v - omega * self.track_width / 2.0
        vr_eff = v + omega * self.track_width / 2.0
        return vl_eff / (1.0 - self.slip_left), vr_eff / (1.0 - self.slip_right)

    def turn_radius(self, v_left: float, v_right: float) -> float:
        """Signed ICR distance from the vehicle centre (inf if straight)."""
        v, omega = self._body_twist(v_left, v_right)
        return math.inf if abs(omega) < 1e-9 else v / omega

    # ---------- odometry ----------
    def step(self, v_left: float, v_right: float, dt: float,
             yaw_rate: float | None = None) -> tuple[float, float, float]:
        """
        Integrate pose over dt (midpoint method).
        If yaw_rate (rad/s, e.g. gyro) is given, it replaces the track-derived
        omega for heading; track speeds still give forward distance.
        """
        v, omega_tracks = self._body_twist(v_left, v_right)
        omega = omega_tracks if yaw_rate is None else yaw_rate
        theta_mid = self.theta + 0.5 * omega * dt
        self.x += v * math.cos(theta_mid) * dt
        self.y += v * math.sin(theta_mid) * dt
        self.theta = wrap_angle(self.theta + omega * dt)
        return self.x, self.y, self.theta


# ---------- calibration (after Mandow et al. [2]) ----------

def slip_from_straight_run(distance_m: float, v_cmd: float, duration_s: float) -> float:
    """s = 1 - d / (v_cmd * T), from a straight run at constant command."""
    if v_cmd == 0 or duration_s <= 0:
        raise ValueError("v_cmd and duration_s must be non-zero")
    return 1.0 - distance_m / (v_cmd * duration_s)


def effective_width_from_spin(heading_change_rad: float, v_cmd: float,
                              duration_s: float) -> float:
    """b_eff = 2 v T / theta, from an in-place spin with vL = -vR = v_cmd."""
    if heading_change_rad == 0:
        raise ValueError("heading_change_rad must be non-zero")
    return abs(2.0 * v_cmd * duration_s / heading_change_rad)


if __name__ == "__main__":
    # --- Calibration example with made-up test data ---
    s_left = slip_from_straight_run(9.70, v_cmd=0.5, duration_s=20.0)
    s_right = slip_from_straight_run(9.55, v_cmd=0.5, duration_s=20.0)
    b_eff = effective_width_from_spin(math.radians(780), v_cmd=0.3, duration_s=10.0)
    print(f"slip_left={s_left:.3f}, slip_right={s_right:.3f}, b_eff={b_eff:.3f} m")

    robot = TrackedKinematics(track_width=b_eff, slip_left=s_left, slip_right=s_right)

    # --- Inverse: desired world rates -> track speeds ---
    # Robot heading 0: moving forward at 0.5 m/s while turning at 0.3 rad/s
    vl, vr = robot.inverse(x_dot=0.5, y_dot=0.0, theta_dot=0.3)
    print(f"Inverse: vL={vl:.3f} m/s, vR={vr:.3f} m/s")

    # --- Forward: track speeds -> world rates (should recover the request) ---
    xd, yd, thd = robot.forward(vl, vr)
    print(f"Forward: x_dot={xd:.3f}, y_dot={yd:.3f}, theta_dot={thd:.3f}")

    # --- Drive for 5 s with track-only heading ---
    dt, T = 0.01, 5.0
    for _ in range(int(T / dt)):
        robot.step(vl, vr, dt)
    print(f"Track-only pose:  x={robot.x:.3f}, y={robot.y:.3f}, "
          f"theta={math.degrees(robot.theta):.1f} deg")

    # --- Same motion with a (simulated) gyro yaw rate ---
    robot_g = TrackedKinematics(track_width=b_eff, slip_left=s_left, slip_right=s_right)
    for _ in range(int(T / dt)):
        robot_g.step(vl, vr, dt, yaw_rate=0.3)   # replace with real gyro reading
    print(f"Gyro-aided pose:  x={robot_g.x:.3f}, y={robot_g.y:.3f}, "
          f"theta={math.degrees(robot_g.theta):.1f} deg")

    # --- Infeasible request: sideways motion at heading 0 ---
    try:
        robot.inverse(x_dot=0.0, y_dot=0.2, theta_dot=0.0)
    except ValueError as e:
        print(f"Rejected: {e}")
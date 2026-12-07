#!/usr/bin/env python3
"""Presentation figures -> presentation/figures/

    python3 presentation/make_figures.py

1. lidar_<pose>.png + lidar_all_poses.png : real LiDAR scans (from capture_sensors.py) drawn on the apartment map,
   with the D435i colour and depth images next to them
2. calibration_before_after.png           : kinematic model, asked vs achieved, and odometry error, before/after calibration
"""
import csv
import importlib.util
import json
import math
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from matplotlib.patches import Circle, Polygon, Rectangle

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent
DATA, FIG = HERE / "data", HERE / "figures"
APT = ROOT.parent / "apartment_env" / "build_apartment.py"
LIDAR_HEIGHT = 0.125 + 0.145          # base height in car mode + LiDAR mount (robot_params.json)
LOG_BEFORE = ROOT / "logs" / "drive_test_20261207_182758.csv"   # uncalibrated (b 0.45, no slip), headless
LOG_AFTER = ROOT / "logs" / "drive_test_20261207_183737.csv"    # calibrated (b 0.73), user's laptop, GUI


def load_apartment():
    spec = importlib.util.spec_from_file_location("apt", APT)
    m = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(m)
    return m


def draw_apartment(ax, A, labels=True):
    for _, x0, x1, y0, y1, rgb in A.FLOORS:
        ax.add_patch(Rectangle((x0, y0), x1 - x0, y1 - y0, color=rgb, alpha=0.25, lw=0))
    for name, parts in A.FURNITURE.items():
        for p in parts:
            if p[0] == "box":
                _, x0, x1, y0, y1, z0, z1, _ = p
                # dark = the LiDAR plane (z = 0.27 m) cuts it, light = below or above the scan plane
                hit = z0 <= LIDAR_HEIGHT <= z1
                ax.add_patch(Rectangle((x0, y0), x1 - x0, y1 - y0, fc="#8a8a8a" if hit else "#d9d9d9",
                                       ec="#6b6b6b", lw=0.4, alpha=0.9, zorder=1))
            elif p[0] == "cyl":
                _, x, y, r, z0, z1, _ = p
                hit = z0 <= LIDAR_HEIGHT <= z1
                ax.add_patch(Circle((x, y), r, fc="#8a8a8a" if hit else "#d9d9d9", ec="#6b6b6b", lw=0.4, zorder=1))
    for name, axis, c, a0, a1, doors in A.WALLS:
        for x0, x1, y0, y1, z0, z1 in A.wall_segments(axis, c, a0, a1, doors):
            if z0 == 0:
                ax.add_patch(Rectangle((x0, y0), x1 - x0, y1 - y0, color="k", zorder=2))
    if labels:
        for label, x, y in (("LIVING", 1.6, 3.95), ("KITCHEN", 8.2, 1.2), ("CORRIDOR", 3.2, 5.45),
                            ("BEDROOM 1", 3.0, 7.2), ("BATH", 5.75, 7.8), ("BEDROOM 2", 9.6, 7.6)):
            ax.text(x, y, label, fontsize=9, weight="bold", alpha=0.45, ha="center", zorder=3)


def scan_points(rec):
    r = np.array(rec["ranges"], float)
    a = rec["angle_min"] + rec["angle_step"] * np.arange(len(r)) + rec["yaw"]
    ok = np.isfinite(r) & (r >= rec["range_min"]) & (r <= rec["range_max"])
    return rec["x"] + r[ok] * np.cos(a[ok]), rec["y"] + r[ok] * np.sin(a[ok])


def draw_robot(ax, rec, color="crimson"):
    x, y, yaw = rec["x"], rec["y"], rec["yaw"]
    L, W = 0.46, 0.50
    c, s = math.cos(yaw), math.sin(yaw)
    corners = [(L / 2, W / 2), (-L / 2, W / 2), (-L / 2, -W / 2), (L / 2, -W / 2)]
    ax.add_patch(Polygon([(x + c * u - s * v, y + s * u + c * v) for u, v in corners],
                         fc=color, ec="k", lw=0.8, zorder=6))
    ax.annotate("", xy=(x + 0.6 * c, y + 0.6 * s), xytext=(x, y),
                arrowprops=dict(arrowstyle="-|>", color="k", lw=1.5), zorder=7)


def finish_map(ax, A):
    ax.set_xlim(-0.3, A.SIZE_X + 0.3)
    ax.set_ylim(-0.3, A.SIZE_Y + 0.3)
    ax.set_aspect("equal")
    ax.set_xlabel("x [m]")
    ax.set_ylabel("y [m]")
    ax.grid(True, alpha=0.25)


def lidar_figures(A):
    recs = [json.loads(p.read_text()) for p in sorted(DATA.glob("*.json"))]
    if not recs:
        print("No captures in presentation/data - run capture_sensors.py in the sim first.")
        return
    order = {"living_room": 0, "corridor_boxes": 1, "kitchen": 2}
    recs.sort(key=lambda r: order.get(r["name"], 9))
    colors = ["#d62728", "#1f77b4", "#2ca02c", "#9467bd"]
    titles = {"living_room": "Living room (start pose)", "corridor_boxes": "Corridor, facing the box pile",
              "kitchen": "Kitchen, facing the island"}

    # --- all scans on one map
    fig, ax = plt.subplots(figsize=(12, 9.6))
    draw_apartment(ax, A)
    for rec, col in zip(recs, colors):
        px, py = scan_points(rec)
        ax.scatter(px, py, s=3, color=col, zorder=5, label=f"{titles.get(rec['name'], rec['name'])}: "
                                                         f"{len(px)} points")
        draw_robot(ax, rec, col)
    finish_map(ax, A)
    ax.legend(loc="upper right", fontsize=9, markerscale=4, framealpha=0.95)
    ax.set_title("Simulated RPLIDAR A1 scans in the apartment (points = real sensor output from Gazebo)\n"
                 f"Dark grey = furniture cut by the scan plane (z = {LIDAR_HEIGHT:.2f} m), "
                 "light grey = lower or higher, invisible to the LiDAR")
    fig.tight_layout()
    fig.savefig(FIG / "lidar_all_poses.png", dpi=130)
    plt.close(fig)
    print("Wrote figures/lidar_all_poses.png")

    # --- one figure per pose: map + scan | RGB | depth
    for rec, col in zip(recs, colors):
        name = rec["name"]
        rgb = np.load(DATA / f"{name}_rgb.npy")
        dep = np.load(DATA / f"{name}_depth.npy").astype(float)
        dep[~np.isfinite(dep) | (dep <= 0)] = np.nan
        fig = plt.figure(figsize=(15, 6.4))
        gs = fig.add_gridspec(2, 2, width_ratios=[1.45, 1], wspace=0.08, hspace=0.18)
        ax = fig.add_subplot(gs[:, 0])
        draw_apartment(ax, A, labels=False)
        px, py = scan_points(rec)
        ax.scatter(px, py, s=4, color=col, zorder=5)
        draw_robot(ax, rec, col)
        finish_map(ax, A)
        wx, wy = 8.0, 5.6                     # window size, kept inside the apartment
        cx = min(max(rec["x"], wx / 2 - 0.3), A.SIZE_X + 0.3 - wx / 2)
        cy = min(max(rec["y"], wy / 2 - 0.3), A.SIZE_Y + 0.3 - wy / 2)
        ax.set_xlim(cx - wx / 2, cx + wx / 2)
        ax.set_ylim(cy - wy / 2, cy + wy / 2)
        ax.set_title(f"LiDAR scan: {len(px)} points (robot at x {rec['x']:.1f}, y {rec['y']:.1f} m, "
                     f"heading {math.degrees(rec['yaw']):.0f}°)")
        a1 = fig.add_subplot(gs[0, 1])
        a1.imshow(rgb)
        a1.set_title("D435i colour image (640×480)")
        a1.axis("off")
        a2 = fig.add_subplot(gs[1, 1])
        im = a2.imshow(dep, cmap="turbo", vmin=0.3, vmax=min(8.0, np.nanmax(dep)))
        h, w = dep.shape
        cd = np.nanmedian(dep[h // 2 - 3:h // 2 + 4, w // 2 - 3:w // 2 + 4])
        a2.plot(w / 2, h / 2, "w+", ms=14, mew=2)
        a2.set_title(f"D435i depth image (centre: {cd:.2f} m)")
        a2.axis("off")
        fig.colorbar(im, ax=a2, fraction=0.035, label="distance [m]")
        fig.suptitle(titles.get(name, name), fontsize=14, weight="bold")
        fig.tight_layout()
        fig.savefig(FIG / f"lidar_{name}.png", dpi=120)
        plt.close(fig)
        print(f"Wrote figures/lidar_{name}.png")


# ------------------------------------------------------------------ calibration
def read_log(path):
    with open(path) as f:
        rows = [{k: float(v) for k, v in r.items()} for r in csv.DictReader(f)]
    return rows


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


def segments(rows):
    segs = {}
    for r in rows:
        k = (r["v_cmd"], r["w_cmd"])
        if k != (0.0, 0.0):
            segs.setdefault(k, []).append(r)
    out = []
    for (v, w), rs in segs.items():
        t = rs[-1]["t"] - rs[0]["t"]
        dth = sum(wrap(b["th_true"] - a["th_true"]) for a, b in zip(rs, rs[1:]))
        dist = sum(math.hypot(b["x_true"] - a["x_true"], b["y_true"] - a["y_true"]) for a, b in zip(rs, rs[1:]))
        out.append(dict(v=v, w=w, t=t, asked_deg=math.degrees(w * t), got_deg=math.degrees(dth),
                        asked_m=abs(v) * t, got_m=dist))
    return out


def odo_error(rows):
    r = rows[-1]
    dist = sum(math.hypot(b["x_true"] - a["x_true"], b["y_true"] - a["y_true"]) for a, b in zip(rows, rows[1:]))
    e_t = math.hypot(r["x_trk"] - r["x_true"], r["y_trk"] - r["y_true"])
    e_g = math.hypot(r["x_gyr"] - r["x_true"], r["y_gyr"] - r["y_true"])
    return 100 * e_t / dist, 100 * e_g / dist, dist


def calibration_figure():
    if not (LOG_BEFORE.exists() and LOG_AFTER.exists()):
        print("Calibration logs missing - skipping calibration figure.")
        return
    cal = json.loads((ROOT / "results" / "kinematics_calibration.json").read_text())
    before, after = read_log(LOG_BEFORE), read_log(LOG_AFTER)
    sb, sa = segments(before), segments(after)
    fig, axs = plt.subplots(1, 3, figsize=(16, 5.4), gridspec_kw={"width_ratios": [1.25, 1, 1]})

    # (a) turns: % of asked angle achieved
    ax = axs[0]
    names = ["Spin in place\n(w = 0.6 rad/s, 4 s)", "Arc\n(v = 0.25 m/s, w = 0.3 rad/s, 6 s)"]
    turn_b = [s for s in sb if s["w"] != 0]
    turn_a = [s for s in sa if s["w"] != 0]
    x = np.arange(len(names))
    asked = [s["asked_deg"] for s in turn_b]
    bars0 = ax.bar(x - 0.27, asked, 0.26, color="#bbbbbb", label="asked")
    bars1 = ax.bar(x, [s["got_deg"] for s in turn_b], 0.26, color="#d62728", label="before (b = 0.45 m)")
    bars2 = ax.bar(x + 0.27, [s["got_deg"] for s in turn_a], 0.26, color="#2ca02c",
                   label=f"after (b_eff = {cal['track_width_eff_m']:.2f} m)")
    for bars, ref in ((bars1, asked), (bars2, asked)):
        for b, r in zip(bars, ref):
            ax.text(b.get_x() + b.get_width() / 2, b.get_height() + 2, f"{b.get_height():.0f}°\n"
                    f"({100 * b.get_height() / r:.0f}%)", ha="center", fontsize=9)
    for b in bars0:
        ax.text(b.get_x() + b.get_width() / 2, b.get_height() + 2, f"{b.get_height():.0f}°", ha="center", fontsize=9)
    ax.set_xticks(x)
    ax.set_xticklabels(names)
    ax.set_ylabel("heading change [deg]")
    ax.set_ylim(0, max(asked) * 1.3)
    ax.set_title("Turning: asked vs achieved")
    ax.legend(loc="upper right", fontsize=9)
    ax.grid(True, axis="y", alpha=0.3)

    # (b) straight / reverse distance
    ax = axs[1]
    st_b = [s for s in sb if s["w"] == 0]
    st_a = [s for s in sa if s["w"] == 0]
    names = ["Forward\n0.3 m/s, 6 s", "Reverse\n0.2 m/s, 3 s"]
    x = np.arange(2)
    ax.bar(x - 0.27, [s["asked_m"] for s in st_b], 0.26, color="#bbbbbb", label="asked")
    b1 = ax.bar(x, [s["got_m"] for s in st_b], 0.26, color="#d62728", label="before")
    b2 = ax.bar(x + 0.27, [s["got_m"] for s in st_a], 0.26, color="#2ca02c", label="after")
    for bars in (b1, b2):
        for b in bars:
            ax.text(b.get_x() + b.get_width() / 2, b.get_height() + 0.03, f"{b.get_height():.2f} m",
                    ha="center", fontsize=9)
    ax.set_xticks(x)
    ax.set_xticklabels(names)
    ax.set_ylabel("distance [m]")
    ax.set_ylim(0, 2.3)
    ax.set_title(f"Straight driving (slip {100 * cal['slip_left']:.1f}%)")
    ax.legend(loc="upper right", fontsize=9)
    ax.grid(True, axis="y", alpha=0.3)

    # (c) odometry error
    ax = axs[2]
    eb_t, eb_g, db = odo_error(before)
    ea_t, ea_g, da = odo_error(after)
    x = np.arange(2)
    b1 = ax.bar(x - 0.18, [eb_t, ea_t], 0.34, color="#ff7f0e", label="encoders only")
    b2 = ax.bar(x + 0.18, [eb_g, ea_g], 0.34, color="#1f77b4", label="encoders + gyro")
    for bars in (b1, b2):
        for b in bars:
            ax.text(b.get_x() + b.get_width() / 2, b.get_height() + 0.5, f"{b.get_height():.1f}%",
                    ha="center", fontsize=9)
    ax.set_xticks(x)
    ax.set_xticklabels([f"before\n({db:.1f} m driven)", f"after\n({da:.1f} m driven)"])
    ax.set_ylabel("position error at the end / distance [%]")
    ax.set_title("Odometry (model step()) vs ground truth")
    ax.legend(loc="upper right", fontsize=9)
    ax.grid(True, axis="y", alpha=0.3)

    fig.suptitle("Skid-steer kinematic model in Gazebo: effect of calibration "
                 f"(straight run → slip {cal['slip_left']:.3f}, spin → effective track width "
                 f"{cal['track_width_eff_m']:.2f} m vs 0.45 m geometric)", fontsize=12, weight="bold")
    fig.tight_layout()
    fig.savefig(FIG / "calibration_before_after.png", dpi=130)
    plt.close(fig)
    print("Wrote figures/calibration_before_after.png")


def main():
    FIG.mkdir(parents=True, exist_ok=True)
    A = load_apartment()
    lidar_figures(A)
    calibration_figure()


if __name__ == "__main__":
    main()

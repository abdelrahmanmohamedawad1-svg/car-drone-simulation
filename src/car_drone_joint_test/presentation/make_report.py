#!/usr/bin/env python3
"""Build the progress report PDF from the figures and results.

    python presentation/make_report.py      (Windows python with reportlab + Pillow)

Output: presentation/Car_Drone_Simulation_Report.pdf
"""
from pathlib import Path

from PIL import Image as PILImage
from reportlab.lib import colors
from reportlab.lib.enums import TA_CENTER
from reportlab.lib.pagesizes import A4
from reportlab.lib.styles import ParagraphStyle, getSampleStyleSheet
from reportlab.lib.units import cm
from reportlab.pdfbase import pdfmetrics
from reportlab.pdfbase.ttfonts import TTFont
from reportlab.platypus import (Image, KeepTogether, PageBreak, Paragraph, SimpleDocTemplate, Spacer, Table,
                                TableStyle)

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent
GP = ROOT.parent
FIG = HERE / "figures"
OUT = HERE / "Car_Drone_Simulation_Report.pdf"

# Arial has the arrows, Greek letters and math symbols the built-in fonts lack
FONTS = Path("C:/Windows/Fonts")
pdfmetrics.registerFont(TTFont("Arial", str(FONTS / "arial.ttf")))
pdfmetrics.registerFont(TTFont("Arial-Bold", str(FONTS / "arialbd.ttf")))
pdfmetrics.registerFont(TTFont("Arial-Italic", str(FONTS / "ariali.ttf")))
pdfmetrics.registerFont(TTFont("Arial-BoldItalic", str(FONTS / "arialbi.ttf")))
pdfmetrics.registerFontFamily("Arial", normal="Arial", bold="Arial-Bold", italic="Arial-Italic",
                              boldItalic="Arial-BoldItalic")

ss = getSampleStyleSheet()
BLUE = colors.HexColor("#1f4e79")
S = {
    "title": ParagraphStyle("t", parent=ss["Title"], fontName="Arial-Bold", fontSize=24, leading=30, textColor=BLUE),
    "sub": ParagraphStyle("s", parent=ss["Normal"], fontName="Arial", fontSize=13, leading=18, alignment=TA_CENTER,
                          textColor=colors.HexColor("#444444")),
    "h1": ParagraphStyle("h1", parent=ss["Heading1"], fontName="Arial-Bold", fontSize=16, leading=20,
                         textColor=BLUE, spaceBefore=6, spaceAfter=8),
    "h2": ParagraphStyle("h2", parent=ss["Heading2"], fontName="Arial-Bold", fontSize=12.5, leading=16,
                         textColor=BLUE, spaceBefore=8, spaceAfter=4),
    "body": ParagraphStyle("b", parent=ss["Normal"], fontName="Arial", fontSize=10, leading=14, spaceAfter=5),
    "bullet": ParagraphStyle("bl", parent=ss["Normal"], fontName="Arial", fontSize=10, leading=14, leftIndent=14,
                             bulletIndent=4, spaceAfter=2),
    "cap": ParagraphStyle("c", parent=ss["Normal"], fontName="Arial-Italic", fontSize=8.8, leading=12,
                          textColor=colors.HexColor("#444444"), spaceBefore=3, spaceAfter=10),
    "cell": ParagraphStyle("cell", parent=ss["Normal"], fontName="Arial", fontSize=8.8, leading=11.5),
    "cellb": ParagraphStyle("cellb", parent=ss["Normal"], fontName="Arial-Bold", fontSize=8.8, leading=11.5,
                            textColor=colors.white),
}
PAGE_W = A4[0] - 3.6 * cm      # usable width


def P(text, style="body"):
    return Paragraph(text, S[style])


def bullets(items):
    return [Paragraph(t, S["bullet"], bulletText="•") for t in items]


def trimmed(path):
    """Copy of the image with the white border cut off (matplotlib figures have wide margins)."""
    from PIL import ImageChops
    im = PILImage.open(path).convert("RGB")
    diff = ImageChops.difference(im, PILImage.new("RGB", im.size, (255, 255, 255)))
    box = diff.point(lambda v: 255 if v > 12 else 0).getbbox()
    if box:
        m = 12
        box = (max(0, box[0] - m), max(0, box[1] - m), min(im.width, box[2] + m), min(im.height, box[3] + m))
        im = im.crop(box)
    out = HERE / "figures" / "_trimmed" / (Path(path).parent.name + "_" + Path(path).name)
    out.parent.mkdir(parents=True, exist_ok=True)
    im.save(out)
    return out


def fig(path, caption, max_h=17 * cm, width=PAGE_W):
    path = trimmed(path)
    w, h = PILImage.open(path).size
    dw = width
    dh = dw * h / w
    if dh > max_h:
        dh, dw = max_h, max_h * w / h
    return KeepTogether([Image(str(path), dw, dh), P(caption, "cap")])


def table(rows, widths, header=True):
    data = [[Paragraph(str(c), S["cellb" if (header and i == 0) else "cell"]) for c in r] for i, r in enumerate(rows)]
    t = Table(data, colWidths=[w * PAGE_W for w in widths], repeatRows=1 if header else 0)
    style = [("GRID", (0, 0), (-1, -1), 0.4, colors.HexColor("#b0b0b0")),
             ("VALIGN", (0, 0), (-1, -1), "MIDDLE"),
             ("TOPPADDING", (0, 0), (-1, -1), 3), ("BOTTOMPADDING", (0, 0), (-1, -1), 3)]
    if header:
        style.append(("BACKGROUND", (0, 0), (-1, 0), BLUE))
    for i in range(1 if header else 0, len(rows)):
        if i % 2 == 0:
            style.append(("BACKGROUND", (0, i), (-1, i), colors.HexColor("#eef3f8")))
    t.setStyle(TableStyle(style))
    return t


def footer(canvas, doc):
    canvas.saveState()
    canvas.setFont("Arial", 8)
    canvas.setFillColor(colors.HexColor("#777777"))
    canvas.drawString(1.8 * cm, 1.1 * cm, "Car–Drone Graduation Project – Simulation Progress Report")
    canvas.drawRightString(A4[0] - 1.8 * cm, 1.1 * cm, f"Page {doc.page}")
    canvas.restoreState()


def build():
    st = []
    # ------------------------------------------------------------ title
    st += [Spacer(1, 4.5 * cm), P("Car–Drone Robot Simulation", "title"), Spacer(1, 0.4 * cm),
           P("Progress report<br/>Robot model · flight controller · ground drive with the kinematic model<br/>"
             "indoor apartment environment · sensor verification", "sub"),
           Spacer(1, 0.8 * cm), P("Gazebo Harmonic (gz-sim 8) · Ubuntu 24.04 (WSL) · 7 December 2026", "sub"),
           Spacer(1, 2.2 * cm)]
    st.append(table([
        ["Part", "Status"],
        ["Robot model generated from one parameter file (CAD meshes, real propulsion, sensors)", "Done"],
        ["Transformation car ↔ drone (two linear actuators, ~10 s)", "Done, tested"],
        ["INAV-like flight controller model (1 kHz, angle → rate PID → mixer, height hold)", "Done, tested"],
        ["Flight: takeoff, attitude / yaw-rate commands, go-to-point, landing", "Done, tested"],
        ["Ground drive through the team's skid-steer kinematic model + odometry + calibration", "Done, tested"],
        ["Indoor apartment environment (12 × 9 m, furnished, drive / fly test features)", "Done, loads, sensors verified"],
        ["Real robot data (CAD masses, thrust test, real-floor calibration)", "Waiting for data"],
        ["Robot with flight controller inside the apartment, test scenarios, maps", "Next"],
    ], [0.72, 0.28]))
    st.append(PageBreak())

    # ------------------------------------------------------------ 1 overview
    st.append(P("1. Project and simulation overview", "h1"))
    st.append(P("The graduation project is a <b>tracked ground robot that transforms into a quadcopter</b>. Two side "
                "pods each carry two propellers; two linear actuators rotate the pods 90° outward so the propellers "
                "face up. On the ground the robot drives on its tracks; when the ground route is blocked or the goal "
                "is raised, it unfolds and flies."))
    st.append(P("The Gazebo simulation is the <b>robot body</b>: the other teams' software sends commands to it and "
                "reads its sensors through Gazebo topics. The same interface will later drive the real robot, so code "
                "tested in the simulation carries over."))
    st.append(P("Control chain", "h2"))
    st.append(table([
        ["Mode", "Chain"],
        ["Ground", "Planning team: desired speed v and turn rate ω → <b>skid-steer kinematic model</b> (inverse) → "
                   "left/right track speeds [m/s] → ÷ wheel radius → wheel speeds [rad/s] → tracks"],
        ["Air", "Position controller on the Jetson (x, y, z target) → roll, pitch, yaw rate, climb rate → "
                "<b>flight controller</b> (real: SpeedyBee F7 V3 with INAV; sim: INAV-like model) → 4 motor speeds"],
        ["Odometry", "Wheel encoders + gyro → kinematic model step() → estimated x, y, heading (as on the real robot); "
                     "simulator ground truth is used only to check it"],
    ], [0.14, 0.86]))
    st.append(P("Robot model (current values, mostly estimates until the real data arrive)", "h2"))
    st.append(table([
        ["Item", "Value", "Source"],
        ["Total mass", "3.81 kg", "Real part weights + estimates"],
        ["Motors / propellers / battery", "T-Motor V2812 925KV, Gemfan 8040 3-blade, 6S", "Real parts"],
        ["Max thrust per motor / thrust-to-weight", "≈ 2.2 kg / 2.35", "Estimated until thrust test"],
        ["Hover speed", "≈ 11,100 RPM (65 % of max)", "Derived"],
        ["Transformation", "≈ 10 s per fold/unfold, max 9.4 N·m", "Actuator stroke real, speed estimated"],
        ["Size car mode / drone mode", "0.50 × 0.46 × 0.23 m / 0.65 m wide with propellers", "CAD layout"],
        ["Sensors", "RPLIDAR A1 (5.5 Hz, 0.15–12 m), RealSense D435i (RGB-D 640×480 @ 15 Hz + IMU), "
                    "FC IMU 250 Hz + barometer 50 Hz, wheel encoders", "Datasheets"],
        ["Not on the robot", "Optical flow, downward rangefinder (switched off in the model)", "Team decision"],
    ], [0.3, 0.45, 0.25]))
    st.append(PageBreak())

    # ------------------------------------------------------------ 2 flight
    st.append(P("2. Flight controller model", "h1"))
    st.append(P("The real flight controller (SpeedyBee F7 V3 running INAV) cannot run inside Gazebo, so an "
                "<b>INAV-like C++ plugin</b> was written with the same structure. It runs at 1 kHz:"))
    st += bullets([
        "<b>Attitude:</b> angle error → P → rate set-point → rate PID (D on measurement) × inertia → torques.",
        "<b>Height:</b> climb-rate command integrates a height reference → vertical-speed PI → thrust, divided by "
        "cos(roll)·cos(pitch).",
        "<b>Mixer:</b> inverse 4×4 allocation (thrust, roll, pitch, yaw torque → 4 rotor forces); on saturation the "
        "torques are kept and the thrust is reduced.",
        "<b>Safety:</b> arms only with the pods unfolded; ground idle; failsafe level hover after 0.5 s without commands.",
    ])
    st.append(fig(ROOT / "results/fc_flight/fc_pretune_steps.png",
                  "Figure 1 – Gains pre-tuned on a Python math model of the robot (estimated mass and inertia) before "
                  "moving to Gazebo: 5° roll step, 30°/s yaw-rate step, 0.5 m/s climb for 2 s.", max_h=5.5 * cm))
    st.append(fig(ROOT / "results/fc_flight/gazebo_step_responses.png",
                  "Figure 2 – Step responses measured in Gazebo. Roll and pitch reach 90 % of a 10° command in 0.42 s / "
                  "0.40 s and settle at about 9.8°; the yaw rate reaches 90 % of 45°/s in 0.23 s and then matches the "
                  "command exactly.", max_h=5.8 * cm))
    st.append(PageBreak())
    st.append(fig(ROOT / "results/fc_flight/gazebo_flight_overview.png",
                  "Figure 3 – One full flight in Gazebo: takeoff to 1.5 m, 10° roll and pitch steps, yaw-rate steps, "
                  "climb to 2.5 m, two go-to-point moves, landing and disarm. Height holds within ±3 mm in hover; the "
                  "motors stay near the 11,100 RPM hover speed with short peaks during fast yaw changes.",
                  max_h=15 * cm))
    st.append(table([
        ["Test (Gazebo)", "Result"],
        ["Hover height hold", "± 3 mm"],
        ["Roll / pitch 10° step", "90 % in 0.42 s / 0.40 s, settles ≈ 9.8°"],
        ["Yaw-rate 45°/s step", "90 % in 0.23 s, exact in steady state"],
        ["Climb 0.5 m/s", "≈ 10 cm overshoot"],
        ["Go-to-point ≈ 23 m back home / to (3, 2, 1.5)", "within 7 cm / reached (3.00, 1.99, 1.50)"],
        ["On the laptop (real-time factor ≈ 45 %)", "takeoff 1 m, yaw 45°/s exact, roll 5° → 4.8°, go-to home"],
    ], [0.5, 0.5]))
    st.append(PageBreak())
    st.append(fig(ROOT / "results/fc_flight/gazebo_goto_path.png",
                  "Figure 4 – Flight path seen from above. Grey: open-loop attitude tests (the robot drifts because "
                  "nothing holds position). Blue: go-to-point returning ≈ 23 m home. Orange: go-to-point to (3, 2). "
                  "The go-to-point controller is a test stand-in for the Low-Level team's position controller.",
                  max_h=11 * cm, width=PAGE_W * 0.8))
    st.append(P("Note: in these tests the position controller uses the simulator's true position. On the real robot "
                "this feedback has to come from localization (LiDAR / camera), which is slower and noisier; there is no "
                "optical flow sensor to hold position."))
    st.append(PageBreak())

    # ------------------------------------------------------------ 3 ground drive
    st.append(P("3. Ground drive with the team's kinematic model", "h1"))
    st.append(P("The team's skid-steer kinematic model (<i>TrackedKinematics</i>, after Siegwart et al. and Mandow et "
                "al.) was connected to the simulation. A body command (v, ω) is converted with the model's "
                "<b>inverse()</b> into left/right track speeds, divided by the wheel radius (0.09 m) and sent to the "
                "wheels at 20 Hz. If a wheel would exceed its 10 rad/s limit, both are scaled together so the turn "
                "radius is kept. At the same time the model's <b>step()</b> integrates the odometry from the wheel "
                "encoders, with and without the flight controller's gyro, exactly as the real robot would."))
    st.append(P("What calibration does", "h2"))
    st.append(P("Tracked robots turn by dragging their tracks sideways over the floor. That friction makes them turn "
                "slower than the ideal formula ω = (v<sub>R</sub> − v<sub>L</sub>) / b predicts, so the model uses an "
                "<b>effective track width</b> b<sub>eff</sub> instead of the geometric one, plus a slip ratio s for "
                "straight driving. Both come from two simple tests, using the model's own calibration functions:"))
    st += bullets([
        "<b>Straight run</b> (both tracks 0.3 m/s for 8 s): 2.386 m instead of 2.400 m → slip s = 0.006 (0.6 %).",
        "<b>Spin in place</b> (−0.2 / +0.2 m/s for 8 s): 251° instead of 407° → b<sub>eff</sub> = 0.73 m "
        "(1.62 × the geometric 0.45 m).",
    ])
    st.append(fig(FIG / "calibration_before_after.png",
                  "Figure 5 – Same test sequence before (b = 0.45 m, no slip) and after calibration. Turns improve from "
                  "58 % / 72 % to 98 % / 97 % of the requested angle; straight driving was already accurate. Right: "
                  "odometry error at the end of the run. The gyro removes almost all heading error; the remaining "
                  "position error comes mainly from the simulated robot sliding sideways during spins, which a "
                  "kinematic model cannot see. The 'before' run was headless and the 'after' run on the laptop, "
                  "with slightly different paths.", max_h=7 * cm))
    st.append(fig(ROOT / "results/ground_drive/drive_test_20261207_183737.png",
                  "Figure 6 – Calibrated test on the laptop: straight 1.8 m → spin → arc → reverse. Top right: the "
                  "wheels follow the model's commands exactly. Bottom left: the turn rate is uneven (stick-slip of the "
                  "simplified tracks). Odometry with encoders + gyro ends 0.21 m from the truth after 4.4 m (4.7 %), "
                  "with a heading error of 0.04°.", max_h=10.5 * cm))
    st.append(PageBreak())

    # ------------------------------------------------------------ 4 apartment
    st.append(P("4. Indoor apartment environment", "h1"))
    st.append(P("A furnished <b>12 × 9 m apartment</b> (living room, kitchen, corridor, two bedrooms, bathroom; "
                "walls and an invisible ceiling at 2.7 m) was built to test the key decision of the project: "
                "<b>when to drive and when to fly</b>. Sizes follow a normal flat and standard furniture. Everything is "
                "generated from one Python description file, so the layout can be changed by editing numbers."))
    st.append(fig(GP / "apartment_env/apartment_top_view.png",
                  "Figure 7 – Top view of the apartment. Black: walls (door widths in red). Furniture is coloured by "
                  "its top height.", max_h=13 * cm))
    st.append(table([
        ["Feature", "Size", "What it tests"],
        ["Box pile across the corridor (only way to bedroom 2)", "0.70 m high", "Ground blocked → unfold, fly over, land, drive on"],
        ["Kitchen island", "1.6 × 0.9 m, top at 0.90 m", "Fly up and land on a raised surface"],
        ["Loft platform with stairs", "0.80 m, steps of 0.20 m", "Raised level the tracks cannot climb → fly"],
        ["Coffee table", "0.36 m free underneath", "Car mode (0.23 m high) drives under, drone mode cannot"],
        ["Bathroom door", "0.70 m", "Drive through (0.50 m); drone mode is 0.65 m wide → do not fly"],
        ["Normal doors / corridor", "0.85–0.90 m / 1.20 m", "Drive through; tight but possible in drone mode"],
    ], [0.38, 0.24, 0.38]))
    st.append(PageBreak())

    # ------------------------------------------------------------ 5 sensors
    st.append(P("5. Sensor verification in the apartment", "h1"))
    st.append(P("The robot was placed in the apartment and its sensors were read at three positions. Every point below "
                "is real simulated sensor output, transformed with the robot's pose and drawn on the floor plan. The "
                "LiDAR scans in a horizontal plane 0.27 m above the floor, so it sees walls, sofa, island and box pile, "
                "but only the legs of tables and nothing of objects that are entirely lower or higher (light grey)."))
    st.append(fig(FIG / "lidar_all_poses.png",
                  "Figure 8 – Three LiDAR scans (1,450 points each) on the apartment map. The points lie exactly on the "
                  "walls and furniture. The living-room scan (red) reaches through the kitchen opening; the corridor "
                  "scan (blue) stops at the box pile and sees the toilet through the bathroom door.", max_h=14 * cm))
    st.append(table([
        ["Sensor (robot at x 1.2, y 3.3, facing east)", "Expected from the layout", "Measured"],
        ["LiDAR front (east wall)", "5.74 m", "5.72 m"],
        ["LiDAR left (corridor wall)", "1.24 m", "1.24 m"],
        ["LiDAR back (west wall)", "1.14 m", "1.13 m"],
        ["LiDAR right (side of the loft platform)", "1.10 m", "1.09 m"],
        ["Depth camera, centre of the image", "5.55 m", "5.55 m"],
        ["Camera IMU / FC IMU (standing still)", "≈ 9.81 m/s², gyro ≈ 0", "9.85 / 9.77 m/s², gyro < 0.01 rad/s"],
        ["Barometer", "≈ 101,325 Pa", "101,319 Pa"],
    ], [0.45, 0.27, 0.28]))
    st.append(PageBreak())
    for name, cap in (("living_room", "Figure 9 – Living room, start pose. The depth camera measures 5.55 m to the "
                                      "east wall at the image centre, matching the layout."),
                      ("corridor_boxes", "Figure 10 – Corridor in front of the box pile, which blocks the ground route. "
                                         "The depth camera sees the boxes 0.81 m ahead; LiDAR outlines the corridor."),
                      ("kitchen", "Figure 11 – Kitchen, facing the island (the landing target). LiDAR outlines the "
                                  "island, counter, walls and stools; the depth image shows the island 1.2 m away.")):
        st.append(fig(FIG / f"lidar_{name}.png", cap, max_h=7.6 * cm))
    st.append(PageBreak())

    # ------------------------------------------------------------ 6 limits / next
    st.append(P("6. Limitations", "h1"))
    st += bullets([
        "Most robot numbers (mass distribution, inertia, thrust, actuator speed, wheel radius) are <b>estimates</b> "
        "until the CAD data and the thrust test arrive. The flight-controller gains must be retuned after that.",
        "The flight controller and the go-to-point test use the simulator's <b>true</b> attitude and position; the real "
        "INAV estimates them from IMU and barometer, and position must come from localization.",
        "The tracks are approximated by hidden wheels; this causes the sideways slide in spins and the uneven turn rate.",
        "The kinematic calibration (0.73 m, 0.006) is from the simulation; the real robot must be calibrated on the real "
        "floor.",
        "In the simulation the propellers have no collision shape, so wall contact of a propeller is not simulated.",
        "The laptop runs the simulation at about 45 % of real time with all sensors.",
        "Furniture is made of simple shapes, so the team's object detector (YOLO, COCO classes) will mostly not "
        "recognise it.",
    ])
    st.append(P("7. Next steps", "h1"))
    st.append(table([
        ["Step", "Owner"],
        ["Fill in the real robot data (CAD mass properties, thrust test, actuator stroke time); update, retune, re-test", "Team + simulation"],
        ["Calibrate the kinematic model on the real robot (straight run + spin, measured by hand)", "Team"],
        ["Add the robot with its flight controller to the apartment; landing on raised surfaces", "Simulation"],
        ["Test scenarios in the apartment: drive, fly over the boxes, land on the island, full mission with mode switching", "Simulation + planning"],
        ["2-D occupancy map (ground) and height map (flight) of the apartment for the planner", "Simulation"],
        ["Real position controller on the Jetson using localization feedback", "Low-Level team"],
        ["Realistic furniture models for perception tests; ROS 2 bridge", "Simulation"],
    ], [0.75, 0.25]))

    doc = SimpleDocTemplate(str(OUT), pagesize=A4, leftMargin=1.8 * cm, rightMargin=1.8 * cm,
                            topMargin=1.6 * cm, bottomMargin=1.8 * cm,
                            title="Car-Drone Robot Simulation - Progress Report", author="GP team",
                            subject="Gazebo simulation progress")
    doc.build(st, onFirstPage=footer, onLaterPages=footer)
    print("Wrote", OUT)


if __name__ == "__main__":
    build()

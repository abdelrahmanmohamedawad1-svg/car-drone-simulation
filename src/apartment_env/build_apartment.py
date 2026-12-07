#!/usr/bin/env python3
"""Generate the apartment test environment (Gazebo Harmonic / SDF 1.9).

    python3 build_apartment.py

Writes:
    apartment/model.config, apartment/model.sdf   reusable static model (include it in any world)
    apartment_world.sdf                           standalone world: physics, lights, ground + apartment

Edit the LAYOUT section below (all numbers in metres, world frame, +X east, +Y north, +Z up),
then run the script again. Never edit the generated .sdf files by hand.
"""
import xml.etree.ElementTree as ET
from pathlib import Path

HERE = Path(__file__).resolve().parent

# =============================================================== LAYOUT
SIZE_X, SIZE_Y = 12.0, 9.0      # outer size of the apartment
WALL_T = 0.12                   # wall thickness
WALL_H = 2.7                    # wall / ceiling height
CEILING = True                  # invisible ceiling (collision only): limits flight to 2.7 m

# Interior walls: (name, axis, fixed coordinate, start, end, [door openings (from, to)])
# axis "x": wall runs along x at y = fixed;  axis "y": wall runs along y at x = fixed
WALLS = [
    ("wall_south", "x", 0.0, 0.0, SIZE_X, []),
    ("wall_north", "x", SIZE_Y, 0.0, SIZE_X, []),
    ("wall_west", "y", 0.0, 0.0, SIZE_Y, []),
    ("wall_east", "y", SIZE_X, 0.0, SIZE_Y, []),
    # living room / kitchen | corridor   (y = 4.6): living-room door 0.90 m
    ("wall_corridor_south", "x", 4.6, 0.0, SIZE_X, [(2.0, 2.9)]),
    # corridor | bedrooms + bath          (y = 5.8): bedroom 1 0.85 m, bath 0.70 m, bedroom 2 0.85 m
    ("wall_corridor_north", "x", 5.8, 0.0, SIZE_X, [(1.5, 2.35), (5.3, 6.0), (9.0, 9.85)]),
    # living room | kitchen               (x = 7.0): open passage 1.2 m
    ("wall_living_kitchen", "y", 7.0, 0.0, 4.6, [(2.0, 3.2)]),
    # bedroom 1 | bath                    (x = 4.5)
    ("wall_bed1_bath", "y", 4.5, 5.8, SIZE_Y, []),
    # bath | bedroom 2                    (x = 7.0)
    ("wall_bath_bed2", "y", 7.0, 5.8, SIZE_Y, []),
]
DOOR_H = 2.05                   # door openings: wall above the door (lintel) from DOOR_H to WALL_H

# Floors (visual only): (name, x0, x1, y0, y1, rgb)
FLOORS = [
    ("floor_living", 0.0, 7.0, 0.0, 4.6, (0.62, 0.48, 0.34)),      # wood
    ("floor_kitchen", 7.0, SIZE_X, 0.0, 4.6, (0.82, 0.82, 0.78)),  # tiles
    ("floor_corridor", 0.0, SIZE_X, 4.6, 5.8, (0.55, 0.42, 0.30)),
    ("floor_bed1", 0.0, 4.5, 5.8, SIZE_Y, (0.50, 0.55, 0.62)),     # carpet
    ("floor_bath", 4.5, 7.0, 5.8, SIZE_Y, (0.85, 0.88, 0.90)),
    ("floor_bed2", 7.0, SIZE_X, 5.8, SIZE_Y, (0.60, 0.52, 0.45)),
]

# Furniture: name -> list of parts.  Part = ("box", x0, x1, y0, y1, z0, z1, rgb)
#                                          ("cyl", x, y, radius, z0, z1, rgb)
#                                          ("sphere", x, y, z, radius, rgb)
WOOD, DARK, FABRIC, WHITE, METAL = (.55, .38, .22), (.15, .15, .17), (.35, .40, .55), (.92, .92, .9), (.6, .62, .65)


def table(x0, x1, y0, y1, top_z, leg=0.05, thick=0.04, rgb=WOOD):
    """Table with four legs: open space under the top (from 0 to top_z - thick)."""
    parts = [("box", x0, x1, y0, y1, top_z - thick, top_z, rgb)]
    for lx, ly in ((x0, y0), (x1 - leg, y0), (x0, y1 - leg), (x1 - leg, y1 - leg)):
        parts.append(("box", lx, lx + leg, ly, ly + leg, 0.0, top_z - thick, rgb))
    return parts


def chair(x, y, facing, rgb=WOOD):
    """Chair 0.45 x 0.45, seat 0.45 m, back 0.9 m. facing: 'n','s','e','w' (direction the sitter looks)."""
    s, h = 0.45, 0.45
    parts = table(x - s / 2, x + s / 2, y - s / 2, y + s / 2, h, leg=0.04, thick=0.04, rgb=rgb)
    bx = {"n": (x - s / 2, x + s / 2, y - s / 2, y - s / 2 + 0.04), "s": (x - s / 2, x + s / 2, y + s / 2 - 0.04, y + s / 2),
          "e": (x - s / 2, x - s / 2 + 0.04, y - s / 2, y + s / 2), "w": (x + s / 2 - 0.04, x + s / 2, y - s / 2, y + s / 2)}[facing]
    parts.append(("box", *bx, h, 0.9, rgb))
    return parts


FURNITURE = {
    # ---------------- living room (x 0-7, y 0-4.6)
    # Loft: raised platform 0.80 m, reachable only by stairs (steps 0.20 m, too high for the tracks)
    "loft_platform": [("box", 0.06, 2.5, 0.06, 2.2, 0.0, 0.8, (.70, .66, .60))],
    "loft_stairs": [("box", 2.5, 2.8, 0.1, 1.0, 0.0, 0.6, (.70, .66, .60)),
                    ("box", 2.8, 3.1, 0.1, 1.0, 0.0, 0.4, (.70, .66, .60)),
                    ("box", 3.1, 3.4, 0.1, 1.0, 0.0, 0.2, (.70, .66, .60))],
    "loft_railing": [("box", 0.06, 2.5, 2.17, 2.2, 0.8, 1.7, METAL),
                     ("box", 2.47, 2.5, 1.0, 2.2, 0.8, 1.7, METAL)],
    "sofa": [("box", 3.8, 6.0, 3.65, 4.5, 0.0, 0.45, FABRIC),          # seat
             ("box", 3.8, 6.0, 4.3, 4.5, 0.45, 0.85, FABRIC),          # back
             ("box", 3.8, 3.98, 3.65, 4.5, 0.45, 0.65, FABRIC),        # arms
             ("box", 5.82, 6.0, 3.65, 4.5, 0.45, 0.65, FABRIC)],
    # Coffee table: 0.36 m free under the top -> car mode (~0.23 m high) fits, drone mode does not
    "coffee_table": table(4.3, 5.5, 2.2, 2.8, 0.42),
    "tv_unit": [("box", 4.0, 5.6, 0.06, 0.5, 0.0, 0.5, DARK)],
    "tv": [("box", 4.2, 5.4, 0.15, 0.2, 0.6, 1.3, (.05, .05, .07)),
           ("box", 4.7, 4.9, 0.12, 0.3, 0.5, 0.6, DARK)],
    "armchair": [("box", 6.0, 6.8, 0.8, 1.6, 0.0, 0.42, FABRIC),
                 ("box", 6.62, 6.8, 0.8, 1.6, 0.42, 0.85, FABRIC)],
    "plant_living": [("cyl", 6.6, 0.4, 0.18, 0.0, 0.4, (.55, .30, .18)),
                     ("sphere", 6.6, 0.4, 0.75, 0.38, (.20, .50, .20))],
    # ---------------- kitchen (x 7-12, y 0-4.6)
    "kitchen_counter": [("box", 7.06, 11.94, 0.06, 0.7, 0.0, 0.9, WHITE),
                        ("box", 7.06, 11.94, 0.06, 0.4, 1.5, 2.2, WHITE)],   # wall cabinets
    "fridge": [("box", 11.2, 11.94, 3.8, 4.54, 0.0, 1.8, METAL)],
    # Kitchen island: 1.6 x 0.9 m top at 0.90 m -> landing target
    "kitchen_island": [("box", 9.0, 10.6, 2.2, 3.1, 0.0, 0.9, (.78, .74, .68))],
    "stool_1": [("cyl", 9.4, 3.5, 0.18, 0.0, 0.65, DARK)],
    "stool_2": [("cyl", 10.2, 3.5, 0.18, 0.0, 0.65, DARK)],
    # ---------------- corridor (y 4.6-5.8)
    # Pile of boxes across the whole corridor (0.70 m high): blocks driving, fly over it
    "corridor_boxes": [("box", 5.6, 6.0, 4.66, 5.74, 0.0, 0.7, (.70, .55, .35)),
                       ("box", 6.0, 6.4, 4.66, 5.2, 0.0, 0.55, (.65, .50, .30)),
                       ("box", 6.0, 6.4, 5.2, 5.74, 0.0, 0.7, (.72, .58, .38))],
    # ---------------- bedroom 1 (x 0-4.5, y 5.8-9)
    "bed_1": [("box", 0.3, 1.9, 6.9, 8.94, 0.0, 0.5, (.85, .85, .9)),
              ("box", 0.3, 1.9, 8.84, 8.94, 0.5, 1.0, WOOD)],
    "wardrobe_1": [("box", 3.3, 4.44, 8.3, 8.94, 0.0, 2.0, WOOD)],
    "nightstand_1": [("box", 2.0, 2.45, 8.45, 8.9, 0.0, 0.5, WOOD)],
    # ---------------- bath (x 4.5-7, y 5.8-9)   door 0.70 m: drone-mode span ~0.65 m -> only 2.5 cm per side
    "bathtub": [("box", 4.56, 6.94, 8.2, 8.94, 0.0, 0.55, WHITE)],
    "toilet": [("box", 6.45, 6.9, 6.6, 7.2, 0.0, 0.42, WHITE)],
    "sink": [("box", 4.56, 5.06, 6.6, 7.3, 0.0, 0.85, WHITE)],
    # ---------------- bedroom 2 (x 7-12, y 5.8-9)
    "bed_2": [("box", 10.5, 11.94, 6.6, 8.6, 0.0, 0.5, (.80, .70, .70))],
    "desk": table(7.1, 8.5, 8.3, 8.94, 0.75),
    "desk_chair": chair(7.8, 7.95, "n"),
    "wardrobe_2": [("box", 7.06, 8.2, 6.0, 6.6, 0.0, 2.0, WOOD)],
    "plant_bed2": [("cyl", 11.6, 6.15, 0.15, 0.0, 0.35, (.55, .30, .18)),
                   ("sphere", 11.6, 6.15, 0.62, 0.3, (.20, .50, .20))],
}

# Ceiling lights: (x, y)
LIGHTS = [(3.5, 2.3), (9.5, 2.3), (6.0, 5.2), (2.2, 7.4), (5.75, 7.4), (9.5, 7.4)]

# =============================================================== SDF helpers


def f(x):
    return f"{x:.4g}" if isinstance(x, float) else str(x)


def sub(parent, tag, text=None, **attrs):
    el = ET.SubElement(parent, tag, {k: str(a) for k, a in attrs.items()})
    if text is not None:
        el.text = " ".join(f(t) for t in text) if isinstance(text, (list, tuple)) else f(text)
    return el


def material(el, rgb):
    m = sub(el, "material")
    sub(m, "ambient", list(rgb) + [1.0])
    sub(m, "diffuse", list(rgb) + [1.0])
    sub(m, "specular", [0.1, 0.1, 0.1, 1.0])


class Builder:
    def __init__(self, link):
        self.link = link
        self.n = 0

    def _shape(self, name, xyz, geom, rgb, collide=True, visual=True):
        self.n += 1
        kinds = (["collision"] if collide else []) + (["visual"] if visual else [])
        for kind in kinds:
            el = sub(self.link, kind, name=f"{name}_{self.n}_{kind[0]}")
            sub(el, "pose", list(xyz) + [0.0, 0.0, 0.0])
            g = sub(el, "geometry")
            tag, vals = geom
            gg = sub(g, tag)
            for k, val in vals.items():
                sub(gg, k, val)
            if kind == "visual" and rgb is not None:
                material(el, rgb)
                sub(el, "cast_shadows", "false")

    def box(self, name, x0, x1, y0, y1, z0, z1, rgb, **kw):
        if x1 - x0 <= 0 or y1 - y0 <= 0 or z1 - z0 <= 0:
            return
        self._shape(name, ((x0 + x1) / 2, (y0 + y1) / 2, (z0 + z1) / 2),
                    ("box", {"size": [x1 - x0, y1 - y0, z1 - z0]}), rgb, **kw)

    def cyl(self, name, x, y, r, z0, z1, rgb, **kw):
        self._shape(name, (x, y, (z0 + z1) / 2), ("cylinder", {"radius": r, "length": z1 - z0}), rgb, **kw)

    def sphere(self, name, x, y, z, r, rgb, **kw):
        self._shape(name, (x, y, z), ("sphere", {"radius": r}), rgb, **kw)


def wall_segments(axis, c, a0, a1, doors):
    """Split a wall into solid pieces (full height) and lintels above the doors."""
    pieces, cur = [], a0
    for d0, d1 in sorted(doors):
        pieces.append((cur, d0, 0.0, WALL_H))
        pieces.append((d0, d1, DOOR_H, WALL_H))
        cur = d1
    pieces.append((cur, a1, 0.0, WALL_H))
    t = WALL_T / 2
    out = []
    for s0, s1, z0, z1 in pieces:
        if s1 - s0 <= 1e-6:
            continue
        if axis == "x":
            out.append((s0, s1, c - t, c + t, z0, z1))
        else:
            out.append((c - t, c + t, s0, s1, z0, z1))
    return out


def build_model(parent):
    model = sub(parent, "model", name="apartment")
    sub(model, "static", "true")
    sub(model, "pose", [0, 0, 0, 0, 0, 0])
    link = sub(model, "link", name="structure")
    b = Builder(link)
    wall_rgb = (0.93, 0.91, 0.86)
    for name, axis, c, a0, a1, doors in WALLS:
        for x0, x1, y0, y1, z0, z1 in wall_segments(axis, c, a0, a1, doors):
            b.box(name, x0, x1, y0, y1, z0, z1, wall_rgb)
    for name, x0, x1, y0, y1, rgb in FLOORS:   # thin visual floors, no collision (no bumps for the tracks)
        b.box(name, x0, x1, y0, y1, 0.0, 0.002, rgb, collide=False)
    if CEILING:
        b.box("ceiling", -0.1, SIZE_X + 0.1, -0.1, SIZE_Y + 0.1, WALL_H, WALL_H + 0.05, None, visual=False)
    for name, parts in FURNITURE.items():
        for p in parts:
            kind, args = p[0], p[1:]
            getattr(b, kind)(name, *args)
    return model


def build_world():
    sdf = ET.Element("sdf", version="1.9")
    w = sub(sdf, "world", name="apartment")
    ph = sub(w, "physics", name="physics", type="ignored")
    sub(ph, "max_step_size", 0.001)
    sub(ph, "real_time_factor", 1)
    sub(w, "gravity", [0, 0, -9.81])
    for fn, nm in (("gz-sim-physics-system", "Physics"), ("gz-sim-user-commands-system", "UserCommands"),
                   ("gz-sim-scene-broadcaster-system", "SceneBroadcaster"), ("gz-sim-imu-system", "Imu"),
                   ("gz-sim-air-pressure-system", "AirPressure")):
        sub(w, "plugin", filename=fn, name=f"gz::sim::systems::{nm}")
    se = sub(w, "plugin", filename="gz-sim-sensors-system", name="gz::sim::systems::Sensors")
    sub(se, "render_engine", "ogre2")
    sc = sub(w, "scene")
    sub(sc, "ambient", [0.45, 0.45, 0.45, 1])
    sub(sc, "background", [0.7, 0.8, 0.9, 1])
    sub(sc, "shadows", "false")
    sun = sub(w, "light", name="sun", type="directional")
    sub(sun, "pose", [0, 0, 10, 0, 0, 0])
    sub(sun, "direction", [-0.5, 0.2, -1])
    sub(sun, "diffuse", [0.7, 0.7, 0.7, 1])
    sub(sun, "cast_shadows", "false")
    for i, (lx, ly) in enumerate(LIGHTS):
        li = sub(w, "light", name=f"ceiling_light_{i + 1}", type="point")
        sub(li, "pose", [lx, ly, WALL_H - 0.15, 0, 0, 0])
        sub(li, "diffuse", [0.9, 0.88, 0.8, 1])
        sub(li, "specular", [0.1, 0.1, 0.1, 1])
        att = sub(li, "attenuation")
        sub(att, "range", 8)
        sub(att, "constant", 0.4)
        sub(att, "linear", 0.1)
        sub(att, "quadratic", 0.02)
        sub(li, "cast_shadows", "false")
    ground = sub(w, "model", name="ground")
    sub(ground, "static", "true")
    gl = sub(ground, "link", name="ground_link")
    for kind in ("collision", "visual"):
        el = sub(gl, kind, name=f"ground_{kind}")
        pl = sub(sub(el, "geometry"), "plane")
        sub(pl, "normal", [0, 0, 1])
        sub(pl, "size", [40, 40])
        if kind == "visual":
            material(el, (0.45, 0.47, 0.45))
    inc = sub(w, "include")
    sub(inc, "uri", "model://apartment")
    sub(inc, "name", "apartment")
    sub(inc, "pose", [0, 0, 0, 0, 0, 0])
    # ---- the robot is NOT included yet. To add it (see README):
    # <include><uri>model://car_drone</uri><pose>1.2 3.3 0.125 0 0 0</pose></include>
    return sdf


def write(el, path):
    ET.indent(el, space="  ")
    path.parent.mkdir(parents=True, exist_ok=True)
    ET.ElementTree(el).write(path, encoding="utf-8", xml_declaration=True)


def main():
    msdf = ET.Element("sdf", version="1.9")
    m = build_model(msdf)
    write(msdf, HERE / "apartment" / "model.sdf")
    (HERE / "apartment" / "model.config").write_text(
        '<?xml version="1.0"?>\n<model>\n  <name>apartment</name>\n  <version>1.0</version>\n'
        '  <sdf version="1.9">model.sdf</sdf>\n  <description>12 x 9 m apartment test environment '
        'for the car-drone robot (generated by build_apartment.py)</description>\n</model>\n')
    write(build_world(), HERE / "apartment_world.sdf")
    shapes = len(m.find("link"))
    print(f"Wrote apartment/model.sdf ({shapes} collision/visual elements) and apartment_world.sdf")
    try:
        preview(HERE / "apartment_top_view.png")
    except ImportError:
        print("(matplotlib not installed: no preview image)")


def preview(path):
    """Top-down drawing: walls, furniture coloured by height, door widths."""
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.patches import Circle, Rectangle
    fig, ax = plt.subplots(figsize=(12, 9.5))
    for name, x0, x1, y0, y1, rgb in FLOORS:
        ax.add_patch(Rectangle((x0, y0), x1 - x0, y1 - y0, color=rgb, alpha=0.35, lw=0))
    cmap = plt.get_cmap("viridis")
    for name, parts in FURNITURE.items():
        top, cx, cy, n = 0.0, 0.0, 0.0, 0
        for p in parts:
            if p[0] == "box":
                _, x0, x1, y0, y1, z0, z1, _ = p
                ax.add_patch(Rectangle((x0, y0), x1 - x0, y1 - y0, color=cmap(min(z1 / 2.2, 1)), alpha=0.85))
                top, cx, cy, n = max(top, z1), cx + (x0 + x1) / 2, cy + (y0 + y1) / 2, n + 1
            elif p[0] == "cyl":
                _, x, y, r, z0, z1, _ = p
                ax.add_patch(Circle((x, y), r, color=cmap(min(z1 / 2.2, 1)), alpha=0.85))
                top, cx, cy, n = max(top, z1), cx + x, cy + y, n + 1
            else:
                _, x, y, z, r, _ = p
                top = max(top, z + r)
        ax.text(cx / n, cy / n, f"{name}\n{top:.2f} m", ha="center", va="center", fontsize=6.5)
    for name, axis, c, a0, a1, doors in WALLS:
        for x0, x1, y0, y1, z0, z1 in wall_segments(axis, c, a0, a1, doors):
            if z0 == 0:
                ax.add_patch(Rectangle((x0, y0), x1 - x0, y1 - y0, color="k"))
        for d0, d1 in doors:
            mx, my = ((d0 + d1) / 2, c) if axis == "x" else (c, (d0 + d1) / 2)
            ax.text(mx, my + (0.18 if axis == "x" else 0), f"door {d1 - d0:.2f}", ha="center", fontsize=7,
                    color="crimson", rotation=0 if axis == "x" else 90)
    for label, x, y in (("LIVING", 1.6, 3.9), ("KITCHEN", 8.2, 1.4), ("CORRIDOR", 3.8, 5.2),
                        ("BEDROOM 1", 3.0, 7.0), ("BATH", 5.75, 7.8), ("BEDROOM 2", 9.6, 7.6)):
        ax.text(x, y, label, fontsize=11, weight="bold", alpha=0.5, ha="center")
    sm = plt.cm.ScalarMappable(cmap=cmap, norm=plt.Normalize(0, 2.2))
    fig.colorbar(sm, ax=ax, shrink=0.7, label="top height [m]")
    ax.set_xlim(-0.5, SIZE_X + 0.5)
    ax.set_ylim(-0.5, SIZE_Y + 0.5)
    ax.set_aspect("equal")
    ax.grid(True, alpha=0.3)
    ax.set_xlabel("x [m]")
    ax.set_ylabel("y [m]")
    ax.set_title(f"Apartment environment {SIZE_X:g} x {SIZE_Y:g} m, walls {WALL_H} m (top view)")
    fig.tight_layout()
    fig.savefig(path, dpi=110)
    print("Wrote", path.name)


if __name__ == "__main__":
    main()

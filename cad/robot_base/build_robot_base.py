#!/usr/bin/env python3
"""
Eurobot 2027 robot base -- parametric FreeCAD generator.

Run headless (STEP/STL/FCStd, no colors):
    freecadcmd build_robot_base.py
Run with GUI (colors + screenshots), then auto-exit:
    ROBOT_BASE_EXIT=1 xvfb-run -a freecad build_robot_base.py

Frame (same as ROS base_footprint):
    origin = ground, midpoint between the two drive-wheel contacts (= rotation center)
    +X forward, +Y left, +Z up, units mm.

Every dimension lives in the PARAMETERS block. Values marked VERIFY come from
seller listings that disagree -- measure your real part with a caliper and edit.
"""

import math
import os

import FreeCAD as App
import Part
import Mesh

V = App.Vector
HERE = os.path.dirname(os.path.abspath(__file__))
OUT = HERE

# =============================================================================
# PARAMETERS
# =============================================================================

# --- Eurobot General Rules 1.2 (F.3 / F.4.c / F.6) ----------------------------
RULE_PERIM_START = 1200.0  # mm, convex hull perimeter at start
RULE_PERIM_DEPLOYED = 1400.0
RULE_HEIGHT = 350.0  # mm (e-stop may reach 375, beacon mast excluded)

# --- Base plate (5 mm aluminium 5754 / 5083, laser or CNC cut) ---------------
PLATE_L = 250.0  # X length
PLATE_W = 314.0  # Y width
PLATE_R = 20.0  # corner radius
PLATE_T = 5.0

# --- Ball caster: Souilah "Roue Folle a Bille en Metal 27mm" (7 TND) ----------
# https://souilah-electronique.tn/moteurs-et-roues/303-roue-folle-a-bille-15mm.html
# Mounted THROUGH the plate: barrel passes a clearance hole in the plate,
# flange bolts on TOP of the plate. Ball and socket hang below the plate.
# Dims from the listing photo scaled on the 27 mm ball + standard values: VERIFY
CASTER_BALL_D = 27.0
CASTER_TOTAL_H = 40.0  # floor -> top of flange (VERIFY with caliper)
CASTER_BARREL_D = 32.0  # socket barrel outer dia at the plate (VERIFY)
CASTER_FLANGE_D = 40.0  # round flange dia (VERIFY)
CASTER_TAB_R = 7.5  # mounting tab end radius (VERIFY)
CASTER_TAB_XY = 18.5  # tab center offset from caster axis (VERIFY)
CASTER_HOLE_PITCH = 36.0  # 2x M4 hole spacing (VERIFY)
CASTER_HOLE_D = 4.3  # M4 clearance (VERIFY)
CASTER_FLANGE_T = 2.5
CASTER_X = 98.0  # front caster at +X, rear at -X; flange tabs stay on the plate

# --- Drive motor: JGB37-520, team STEP model (motor + its bracket) ------------
# STEP frame: axis along X, shaft towards -X, flange underside on y=8, 2 solids
MOTOR_STEP = os.path.join(HERE, "parts", "JGB37-520_motor_and_bracket.step")
SHAFT_D = 6.0  # D-shaft
SHAFT_L = 15.5
SHAFT_OFFSET = 7.0  # output shaft offset from gearbox axis
SHAFT_ABOVE_FLANGE = 19.945  # shaft axis above the bracket mounting face
GB_D = 36.8  # gearbox diameter
BRK_T = 3.45  # bracket plate thickness
MOTOR_BODY = 60.65  # bracket outer face -> terminal tips (no encoder cap)

# --- Drive wheel: 85 mm rubber wheel + 6 mm hex coupler -----------------------
WHEEL_D = 85.0
WHEEL_W = 38.0  # VERIFY: listings vary
WHEEL_GAP = 3.0  # bracket outer face -> wheel inner face

# --- Electronics (placeholders, real outlines) --------------------------------
STANDOFF_H = 6.0
GY521 = dict(l=21.2, w=16.4, t=1.6)
# l runs along Y, w along X; holes = (along_l, along_w) from the x0/y0 corner
PI5 = dict(l=56.0, w=85.0, h=17.0, xy=(-120.0, -28.0),
           holes=[(3.5, 3.5), (52.5, 3.5), (3.5, 81.5), (52.5, 81.5)])
STM32 = dict(l=90.0, w=65.0, h=12.0, xy=(30.0, -45.0),  # VERIFY: F4DISCOVERY
             holes=[(3.0, 3.0), (87.0, 3.0), (3.0, 62.0), (87.0, 62.0)])
L298N = dict(l=43.0, w=43.0, h=30.0, xy=(30.0, 52.0),  # VERIFY hole inset
             holes=[(1.5, 1.5), (41.5, 1.5), (1.5, 41.5), (41.5, 41.5)])
BATT = dict(l=95.0, w=43.0, h=25.0, xy=(-118.0, 58.0))  # VERIFY battery size

# --- Upper-deck standoffs (M4) ------------------------------------------------
DECK_STANDOFF_H = 80.0
DECK_STANDOFF_XY = (113.0, 145.0)

# =============================================================================
# DERIVED LAYOUT  (left side, +Y; right side is mirrored)
# =============================================================================

HALF_W = PLATE_W / 2.0
HALF_L = PLATE_L / 2.0
Z_AXLE = WHEEL_D / 2.0  # drive axle height
Z_MOTOR = Z_AXLE + SHAFT_OFFSET  # gearbox axis above shaft -> motor clears plate
PT = Z_AXLE - SHAFT_ABOVE_FLANGE  # bracket sits flat on the plate
PLATE_Z0 = PT - PLATE_T

RAIL = 6.0  # solid plate strip outside the wheel slots
SLOT_CLEAR = 2.0  # wheel -> slot edge
# Odometry = motor Hall encoders only, so push wheels to the edge: widest track
WHEEL_Y1 = HALF_W - RAIL - SLOT_CLEAR  # drive wheel outer face
WHEEL_Y0 = WHEEL_Y1 - WHEEL_W
BRK_Y1 = WHEEL_Y0 - WHEEL_GAP  # bracket outer face
FACE_Y = BRK_Y1 - BRK_T  # gearbox face
MOTOR_Y_END = BRK_Y1 - MOTOR_BODY

DRIVE_TRACK = 2.0 * (WHEEL_Y0 + WHEEL_Y1) / 2.0

# =============================================================================
# GEOMETRY HELPERS
# =============================================================================


def rbox(x0, x1, y0, y1, z0, z1, r=0.0):
    """Axis-aligned box, optional fillet on vertical edges."""
    b = Part.makeBox(x1 - x0, y1 - y0, z1 - z0, V(x0, y0, z0))
    if r > 0:
        edges = [e for e in b.Edges
                 if abs(e.Vertexes[0].Point.z - e.Vertexes[1].Point.z) > 1e-6]
        b = b.makeFillet(r, edges)
    return b


def cyl_y(r, y0, y1, x, z):
    return Part.makeCylinder(r, y1 - y0, V(x, y0, z), V(0, 1, 0))


def cyl_z(r, z0, z1, x, y):
    return Part.makeCylinder(r, z1 - z0, V(x, y, z0), V(0, 0, 1))


def cyl_x(r, x0, x1, y, z):
    return Part.makeCylinder(r, x1 - x0, V(x0, y, z), V(1, 0, 0))


def fuse_all(shapes):
    s = shapes[0]
    for o in shapes[1:]:
        s = s.fuse(o)
    return s.removeSplitter()


def cut_all(base, tools):
    for t in tools:
        base = base.cut(t)
    return base


def mirror_y(s):
    return s.mirror(V(0, 0, 0), V(0, 1, 0))


def mirror_x(s):
    return s.mirror(V(0, 0, 0), V(1, 0, 0))


def holes_z(pts, d, z0=-50.0, z1=500.0):
    return [cyl_z(d / 2.0, z0, z1, x, y) for x, y in pts]


# =============================================================================
# PART BUILDERS  (each returns left-side / reference-pose shape)
# =============================================================================


def bracket_base_holes():
    return [(sx * 15.0, y) for sx in (-1, 1) for y in (BRK_Y1 - 11.35, BRK_Y1 - 35.35)]


def jgb37_step():
    """Team STEP placed on the left side: shaft towards +Y, flange underside on PT.
    Returns (motor, bracket)."""
    motor, brk = Part.read(MOTOR_STEP).Solids
    off = V(0, BRK_Y1 - 64.35, Z_AXLE - 27.945)
    placed = []
    for s in (motor, brk):
        s = s.copy()
        s.transformShape(App.Matrix(0, 0, -1, 0, -1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 0, 1))
        placed.append(s.translated(off))
    return placed


def jgb37_motor():
    return jgb37_step()[0]


def motor_bracket():
    return jgb37_step()[1]


def drive_wheel():
    w = cyl_y(WHEEL_D / 2.0, WHEEL_Y0, WHEEL_Y1, 0, Z_AXLE)
    circ = [e for e in w.Edges if e.Curve.TypeId == 'Part::GeomCircle']
    w = w.makeFillet(5.0, circ)
    recess = cyl_y(25.0, WHEEL_Y1 - 8.0, WHEEL_Y1 + 1, 0, Z_AXLE)
    bore = cyl_y(SHAFT_D / 2.0, WHEEL_Y0 - 1, WHEEL_Y1 + 1, 0, Z_AXLE)
    hub = cyl_y(9.0, WHEEL_Y1 - 8.0, WHEEL_Y1 - 2.0, 0, Z_AXLE)
    return w.cut(recess).fuse(hub).cut(bore).removeSplitter()


def ball_caster():
    """Through-plate mount: ball on the floor, socket barrel through a 34 mm
    plate hole, flange bolted on the plate top."""
    r = CASTER_BALL_D / 2.0
    ztop = PT  # plate top face
    barrel = Part.makeCone(CASTER_BARREL_D / 2.0, 10.0, ztop - 8.0, V(0, 0, 8.0))
    flange = cyl_z(CASTER_FLANGE_D / 2.0, ztop, ztop + CASTER_FLANGE_T, 0, 0)
    tabs = [cyl_z(CASTER_TAB_R, ztop, ztop + CASTER_FLANGE_T,
                  sx * CASTER_TAB_XY, 0) for sx in (-1, 1)]
    c = fuse_all([barrel, flange, Part.makeSphere(r, V(0, 0, r))] + tabs)
    return cut_all(c, holes_z([(-CASTER_HOLE_PITCH / 2.0, 0), (CASTER_HOLE_PITCH / 2.0, 0)],
                              CASTER_HOLE_D, ztop - 1.0, ztop + CASTER_FLANGE_T + 1.0))


def board(x0, y0, l_y, w_x, h, holes_local, name):
    """Board with long side along Y. holes_local = (along_l, along_w) from corner."""
    z0 = PT + STANDOFF_H
    b = rbox(x0, x0 + w_x, y0, y0 + l_y, z0, z0 + 1.6)
    comp = rbox(x0 + 2, x0 + w_x - 2, y0 + 2, y0 + l_y - 2, z0 + 1.6, z0 + h)
    pts = [(x0 + hw, y0 + hl) for hl, hw in holes_local]
    b = cut_all(b, holes_z(pts, 2.7, z0 - 1, z0 + 3))
    so = fuse_all([cyl_z(2.75, PT, z0, x, y) for x, y in pts])
    return b.fuse(comp).removeSplitter(), so, pts


# =============================================================================
# ASSEMBLY
# =============================================================================

C_ALU = (0.75, 0.77, 0.80)
C_PRINT = (0.15, 0.45, 0.85)
C_MOTOR = (0.55, 0.55, 0.58)
C_RUBBER = (0.08, 0.08, 0.08)
C_STEEL = (0.85, 0.85, 0.88)
C_PCB = (0.0, 0.45, 0.20)
C_BATT = (0.95, 0.75, 0.10)
C_ENC = (0.20, 0.20, 0.22)
C_RED = (0.85, 0.15, 0.10)
C_GHOST = (0.70, 0.70, 0.70)

parts = []  # (group, name, shape, color, fabricate, transparency)


def add(group, name, shape, color, fab=False, transp=0):
    parts.append((group, name, shape, color, fab, transp))


def add_lr(group, name, shape, color, fab=False, transp=0):
    add(group, name + "_L", shape, color, fab, transp)
    add(group, name + "_R", mirror_y(shape), color, False, transp)


def build():
    plate_holes = []  # (x, y, d)

    # --- drive ---
    add_lr("Drive", "Motor_JGB37_520", jgb37_motor(), C_MOTOR)
    add_lr("Drive", "Motor_Bracket", motor_bracket(), C_PRINT, fab=True)
    add_lr("Drive", "Drive_Wheel_85", drive_wheel(), C_RUBBER)
    for x, y in bracket_base_holes():
        plate_holes += [(x, y, 3.4), (x, -y, 3.4)]

    # --- casters (through-plate mount: barrel hole + 2x M4 from the top) ---
    cb = ball_caster()
    for sx, tag in ((1, "Front"), (-1, "Rear")):
        add("Casters", "Caster_Ball_" + tag, cb.translated(V(sx * CASTER_X, 0, 0)), C_ENC)
        plate_holes.append((sx * CASTER_X, 0, CASTER_BARREL_D + 2.0))  # barrel pass-through
        for hx in (-CASTER_HOLE_PITCH / 2, CASTER_HOLE_PITCH / 2):
            plate_holes.append((sx * CASTER_X + hx, 0, CASTER_HOLE_D))

    # --- sensors ---
    g = GY521
    imu, imu_so, pts = board(96.0, 28.0, g['w'], g['l'], 4.0, [(2.5, 2.5), (g['w'] - 2.5, 2.5)], "imu")
    add("Sensors", "IMU_MPU6050_GY521", imu, C_PCB)
    add("Sensors", "IMU_Standoffs", imu_so, C_STEEL)
    plate_holes += [(x, y, 3.4) for x, y in pts]

    # --- electronics: Pi 5, STM32F407, L298N driver, battery strap slots ---
    for name, b, color, grp in (("Raspberry_Pi_5", PI5, C_PCB, "Compute"),
                                ("STM32F407", STM32, C_PCB, "Compute"),
                                ("L298N_Driver", L298N, C_ENC, "Power")):
        pcb, so, pts = board(b['xy'][0], b['xy'][1], b['l'], b['w'], b['h'], b['holes'], name)
        add(grp, name, pcb, color)
        add(grp, name + "_Standoffs", so, C_STEEL)
        plate_holes += [(x, y, 3.4) for x, y in pts]
    bx0, by0 = BATT['xy']
    add("Power", "Battery_4S", rbox(bx0, bx0 + BATT['l'], by0, by0 + BATT['w'],
                                    PT + STANDOFF_H, PT + STANDOFF_H + BATT['h']), C_BATT)

    # --- upper deck standoffs (ghost) ---
    sx, sy = DECK_STANDOFF_XY
    so = fuse_all([cyl_z(4.0, PT, PT + DECK_STANDOFF_H, ix * sx, iy * sy)
                   for ix in (-1, 1) for iy in (-1, 1)])
    add("Structure", "Deck_Standoffs_M4_80mm", so, C_GHOST, transp=60)
    plate_holes += [(ix * sx, iy * sy, 4.3) for ix in (-1, 1) for iy in (-1, 1)]

    # --- base plate ---
    plate = rbox(-HALF_L, HALF_L, -HALF_W, HALF_W, PLATE_Z0, PT, PLATE_R)
    cuts = []
    for s in (1, -1):
        y_in = s * (WHEEL_Y0 - 2.0)
        y_out = s * (HALF_W - RAIL)
        drive = rbox(-(WHEEL_D / 2 + 4), WHEEL_D / 2 + 4, min(y_in, y_out), max(y_in, y_out),
                     PLATE_Z0 - 1, PT + 1, 3.0)
        cuts.append(drive)
    for sx in (bx0 + 12.0, bx0 + BATT['l'] - 12.0):  # velcro straps under the battery
        cuts.append(rbox(sx - 2.0, sx + 2.0, by0 - 4.0, by0 + BATT['w'] + 4.0, PLATE_Z0 - 1, PT + 1))
    cuts += [cyl_z(dd / 2.0, PLATE_Z0 - 1, PT + 1, x, y) for x, y, dd in plate_holes]
    plate = cut_all(plate, cuts)
    parts.insert(0, ("Structure", "Base_Plate_5mm_Alu", plate, C_ALU, True, 0))


# =============================================================================
# CHECKS
# =============================================================================


def convex_hull(points):
    pts = sorted(set(points))
    if len(pts) < 3:
        return pts

    def cross(o, a, b):
        return (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0])

    lower, upper = [], []
    for p in pts:
        while len(lower) >= 2 and cross(lower[-2], lower[-1], p) <= 0:
            lower.pop()
        lower.append(p)
    for p in reversed(pts):
        while len(upper) >= 2 and cross(upper[-2], upper[-1], p) <= 0:
            upper.pop()
        upper.append(p)
    return lower[:-1] + upper[:-1]


def checks():
    print("\n=== RULE CHECKS (Eurobot General Rules 1.2) ===")
    pts = []
    zmax = 0.0
    for _, name, s, *_ in parts:
        for p in s.tessellate(0.5)[0]:
            pts.append((round(p.x, 3), round(p.y, 3)))
        zmax = max(zmax, s.BoundBox.ZMax)
    hull = convex_hull(pts)
    per = sum(math.dist(hull[i], hull[(i + 1) % len(hull)]) for i in range(len(hull)))
    print(f"  start perimeter : {per:7.1f} mm  (limit {RULE_PERIM_START:.0f}) "
          f"{'OK' if per <= RULE_PERIM_START else 'FAIL'}  margin {RULE_PERIM_START - per:.0f} mm")
    print(f"  max height      : {zmax:7.1f} mm  (limit {RULE_HEIGHT:.0f}) "
          f"{'OK' if zmax <= RULE_HEIGHT else 'FAIL'}")

    print("\n=== GROUND CONTACT ===")
    for _, name, s, *_ in parts:
        if any(k in name for k in ("Drive_Wheel", "ORing", "Caster_")):
            print(f"  {name:28s} zmin = {s.BoundBox.ZMin:6.2f}")

    print("\n=== INTERFERENCE (volume > 0.5 mm^3) ===")
    n_bad = 0
    for i in range(len(parts)):
        for j in range(i + 1, len(parts)):
            a, b = parts[i][2], parts[j][2]
            if not a.BoundBox.intersect(b.BoundBox):
                continue
            if "Spring" in parts[i][1] and "Spring" in parts[j][1]:
                continue
            try:
                v = a.common(b).Volume
            except Exception:
                continue
            if v > 0.5:
                n_bad += 1
                print(f"  CLASH {parts[i][1]} x {parts[j][1]}: {v:.1f} mm^3")
    print("  none" if n_bad == 0 else f"  {n_bad} clashes")

    print("\n=== KEY NUMBERS (CAD geometry) ===")
    print(f"  wheel diameter        {WHEEL_D:.1f} mm")
    print(f"  wheel track (c-c)     {DRIVE_TRACK:.1f} mm")
    print(f"  plate                 {PLATE_L:.0f} x {PLATE_W:.0f} x {PLATE_T:.0f} mm, "
          f"underside {PLATE_Z0:.1f} mm above floor")
    print(f"  motor end gap (center){2 * MOTOR_Y_END:.1f} mm")
    print(f"  space under plate    {PLATE_Z0:.2f} mm = caster height (match the bought caster)")
    print(f"  motor -> plate gap    {Z_MOTOR - GB_D / 2 - (PT + BRK_T):.1f} mm (over bracket flange)")
    print(f"  plate mass (alu)      {parts[0][2].Volume * 2.7e-6:.3f} kg")
    return per, zmax, n_bad


# =============================================================================
# MAIN
# =============================================================================


# =============================================================================
# URDF EXPORT  ->  myrobot_description (meshes + robot_base_cad.xacro)
# =============================================================================

DESC_PKG = os.path.normpath(os.path.join(HERE, "..", "..", "src", "myrobot_description"))
MESH_DIR = os.path.join(DESC_PKG, "meshes", "robot_base")
MESH_URI = "package://myrobot_description/meshes/robot_base"
XACRO_OUT = os.path.join(DESC_PKG, "urdf", "robot", "robot_base_cad.xacro")

# Mass per part (kg). Bought parts: estimates, weigh them and edit.
# Others: density (kg/mm^3) x CAD volume.
MASS_FIXED = {
    "Motor_JGB37_520": 0.200,
    "Drive_Wheel_85": 0.075,
    "Caster_Ball": 0.045,
    "IMU_MPU6050_GY521": 0.005,
    "Deck_Standoffs_M4_80mm": 0.050,
}
DENSITY = {
    "Base_Plate": 2.70e-6,  # aluminium
    "Motor_Bracket": 0.80e-6,  # printed PETG ~60 % infill
}
DENSITY_DEFAULT = 1.0e-6


def part_mass(name, shape):
    for k, m in MASS_FIXED.items():
        if name.startswith(k):
            return m
    for k, rho in DENSITY.items():
        if name.startswith(k):
            return rho * shape.Volume
    return DENSITY_DEFAULT * shape.Volume


def mass_props(items):
    """items: [(mass kg, shape mm)] -> mass, CoM (mm), inertia about CoM (kg m^2, 3x3)."""
    def com(s):  # works for Solid and Compound
        vol = sum(so.Volume for so in s.Solids)
        p = V(0, 0, 0)
        for so in s.Solids:
            p += so.CenterOfMass * (so.Volume / vol)
        return p

    M = sum(m for m, _ in items)
    c = V(0, 0, 0)
    for m, s in items:
        c += com(s) * m
    c = c * (1.0 / M)
    I = [[0.0] * 3 for _ in range(3)]
    for m, s in items:
        vol = sum(so.Volume for so in s.Solids)
        for so in s.Solids:
            mi = m * so.Volume / vol
            J = so.MatrixOfInertia  # unit density, about solid CoM, mm^5
            Jl = [[J.A11, J.A12, J.A13], [J.A21, J.A22, J.A23], [J.A31, J.A32, J.A33]]
            d = so.CenterOfMass - c
            dv = [d.x, d.y, d.z]
            dd = d.x * d.x + d.y * d.y + d.z * d.z
            for a in range(3):
                for b in range(3):
                    I[a][b] += Jl[a][b] * mi / so.Volume + mi * ((dd if a == b else 0.0) - dv[a] * dv[b])
    I = [[v * 1e-6 for v in row] for row in I]  # kg mm^2 -> kg m^2
    return M, c, I


def write_mesh(shape, path, offset):
    import MeshPart
    s = shape.translated(offset)
    m = MeshPart.meshFromShape(Shape=s, LinearDeflection=0.2, AngularDeflection=0.35)
    m.write(path)


def inertial_xml(M, c, I, frame_off):
    o = c + frame_off
    return (f'    <inertial>\n'
            f'      <origin xyz="{o.x / 1000:.5f} {o.y / 1000:.5f} {o.z / 1000:.5f}" rpy="0 0 0"/>\n'
            f'      <mass value="{M:.4f}"/>\n'
            f'      <inertia ixx="{I[0][0]:.4e}" ixy="{I[0][1]:.4e}" ixz="{I[0][2]:.4e}" '
            f'iyy="{I[1][1]:.4e}" iyz="{I[1][2]:.4e}" izz="{I[2][2]:.4e}"/>\n'
            f'    </inertial>\n')


def export_urdf():
    os.makedirs(MESH_DIR, exist_ok=True)
    by_name = {nm: s for _, nm, s, *_ in parts}

    # base_link frame = base_footprint lifted to axle height
    base_off = V(0, 0, -Z_AXLE)
    wheel_names = ("Drive_Wheel_85_L", "Drive_Wheel_85_R")
    caster_names = ("Caster_Ball_Front", "Caster_Ball_Rear")
    base_items = [(part_mass(nm, s), s) for _, nm, s, *_ in parts
                  if nm not in wheel_names + caster_names]
    write_mesh(Part.makeCompound([s for _, s in base_items]),
               os.path.join(MESH_DIR, "base_link.stl"), base_off)
    Mb, cb, Ib = mass_props(base_items)

    yc = (WHEEL_Y0 + WHEEL_Y1) / 2.0
    wl = by_name["Drive_Wheel_85_L"]
    wr = by_name["Drive_Wheel_85_R"]
    write_mesh(wl, os.path.join(MESH_DIR, "left_wheel.stl"), V(0, -yc, -Z_AXLE))
    write_mesh(wr, os.path.join(MESH_DIR, "right_wheel.stl"), V(0, yc, -Z_AXLE))
    Mw, cw, Iw = mass_props([(part_mass("Drive_Wheel_85", wl), wl)])

    rb = CASTER_BALL_D / 2.0
    cf = by_name["Caster_Ball_Front"]
    write_mesh(cf, os.path.join(MESH_DIR, "caster.stl"), V(-CASTER_X, 0, -rb))
    Mc, cc, Ic = mass_props([(part_mass("Caster_Ball", cf), cf)])

    imu = by_name["IMU_MPU6050_GY521"].BoundBox
    imu_xyz = V(imu.Center.x, imu.Center.y, imu.ZMin + 0.8 - Z_AXLE)

    m = lambda v: f"{v / 1000.0:.5f}"  # mm -> m

    def wheel(side, sy, mesh, com):
        return f'''
  <link name="{side}_wheel_link">
    <visual>
      <geometry><mesh filename="{MESH_URI}/{mesh}" scale="0.001 0.001 0.001"/></geometry>
      <material name="tire_black"/>
    </visual>
    <collision>
      <origin xyz="0 0 0" rpy="${{pi/2}} 0 0"/>
      <geometry><cylinder radius="{m(WHEEL_D / 2)}" length="{m(WHEEL_W)}"/></geometry>
    </collision>
{inertial_xml(Mw, com, Iw, V(0, 0, 0))}  </link>

  <joint name="{side}_wheel_joint" type="continuous">
    <parent link="base_link"/>
    <child link="{side}_wheel_link"/>
    <origin xyz="0 {m(sy * yc)} 0" rpy="0 0 0"/>
    <axis xyz="0 1 0"/>
  </joint>
'''

    def caster(tag, sx):
        return f'''
  <link name="{tag}_caster_wheel_link">
    <visual>
      <geometry><mesh filename="{MESH_URI}/caster.stl" scale="0.001 0.001 0.001"/></geometry>
      <material name="caster_black"/>
    </visual>
    <collision>
      <geometry><sphere radius="{m(rb)}"/></geometry>
    </collision>
{inertial_xml(Mc, cc - V(CASTER_X, 0, rb), Ic, V(0, 0, 0))}  </link>

  <joint name="{tag}_caster_wheel_joint" type="fixed">
    <parent link="base_link"/>
    <child link="{tag}_caster_wheel_link"/>
    <origin xyz="{m(sx * CASTER_X)} 0 {m(rb - Z_AXLE)}" rpy="0 0 0"/>
  </joint>
'''

    bb = Part.makeCompound([s for _, s in base_items]).BoundBox
    xml = f'''<?xml version="1.0"?>
<!--
  GENERATED by Eurobot/robot_base/build_robot_base.py. Do not edit by hand.
  Edit the CAD parameters and rebuild instead.
  Frames: base_footprint on floor at rotation center, base_link at axle height.
  Masses of bought parts are estimates (MASS_FIXED in the script).
-->
<robot xmlns:xacro="http://www.ros.org/wiki/xacro">

  <material name="chassis_grey"><color rgba="0.75 0.77 0.80 1"/></material>
  <material name="tire_black"><color rgba="0.08 0.08 0.08 1"/></material>
  <material name="caster_black"><color rgba="0.20 0.20 0.22 1"/></material>
  <material name="imu_green"><color rgba="0.0 0.45 0.20 1"/></material>

  <link name="base_footprint"/>

  <link name="base_link">
    <visual>
      <geometry><mesh filename="{MESH_URI}/base_link.stl" scale="0.001 0.001 0.001"/></geometry>
      <material name="chassis_grey"/>
    </visual>
    <collision>
      <origin xyz="{m(bb.Center.x)} {m(bb.Center.y)} {m(bb.Center.z - Z_AXLE)}" rpy="0 0 0"/>
      <geometry><box size="{m(bb.XLength)} {m(bb.YLength)} {m(bb.ZLength)}"/></geometry>
    </collision>
{inertial_xml(Mb, cb, Ib, base_off)}  </link>

  <joint name="base_joint" type="fixed">
    <parent link="base_footprint"/>
    <child link="base_link"/>
    <origin xyz="0 0 {m(Z_AXLE)}" rpy="0 0 0"/>
  </joint>
{wheel("left", 1, "left_wheel.stl", cw - V(0, yc, Z_AXLE))}{wheel("right", -1, "right_wheel.stl", V(cw.x, -(cw.y - yc), cw.z - Z_AXLE))}{caster("front", 1)}{caster("rear", -1)}
  <link name="imu_link"/>

  <joint name="imu_joint" type="fixed">
    <parent link="base_link"/>
    <child link="imu_link"/>
    <origin xyz="{m(imu_xyz.x)} {m(imu_xyz.y)} {m(imu_xyz.z)}" rpy="0 0 0"/>
  </joint>

</robot>
'''
    with open(XACRO_OUT, "w") as f:
        f.write(xml)
    print("\n=== URDF ===")
    print(f"  {XACRO_OUT}")
    print(f"  meshes -> {MESH_DIR}")
    print(f"  masses: base {Mb:.3f} kg, wheel {Mw:.3f} kg x2, caster {Mc:.3f} kg x2, "
          f"total {Mb + 2 * Mw + 2 * Mc:.3f} kg")
    print(f"  base CoM (footprint frame, mm): {cb.x:.1f} {cb.y:.1f} {cb.z:.1f}")


def main():
    build()
    checks()
    export_urdf()

    name = "Eurobot_Robot_Base"
    if App.listDocuments().get(name):
        App.closeDocument(name)
    doc = App.newDocument(name)
    groups = {}
    objs = []
    for grp, nm, shape, color, fab, transp in parts:
        if grp not in groups:
            groups[grp] = doc.addObject("App::DocumentObjectGroup", grp)
        o = doc.addObject("Part::Feature", nm)
        o.Shape = shape
        groups[grp].addObject(o)
        objs.append((o, color, fab, transp))
    doc.recompute()

    os.makedirs(os.path.join(OUT, "parts"), exist_ok=True)
    import Import
    Import.export([o for o, *_ in objs], os.path.join(OUT, "robot_base_assembly.step"))
    for o, _, fab, _ in objs:
        if fab:
            base = os.path.join(OUT, "parts", o.Name)
            o.Shape.exportStep(base + ".step")
            Mesh.export([o], base + ".stl")

    # 2D outline of the base plate for laser / CNC
    try:
        import importDXF
        plate = objs[0][0]
        sec = plate.Shape.slice(V(0, 0, 1), PLATE_Z0 + PLATE_T / 2.0)
        tmp = doc.addObject("Part::Feature", "Plate_Outline_2D")
        tmp.Shape = Part.Compound(sec).translated(V(0, 0, -(PLATE_Z0 + PLATE_T / 2.0)))
        importDXF.export([tmp], os.path.join(OUT, "parts", "Base_Plate_5mm_Alu.dxf"))
        doc.removeObject(tmp.Name)
    except Exception as exc:  # DXF is optional
        print("DXF export skipped:", exc)

    if App.GuiUp:
        import FreeCADGui as Gui
        for o, color, _, transp in objs:
            vo = o.ViewObject
            vo.ShapeColor = color
            vo.Transparency = transp
        Gui.SendMsgToActiveView("ViewFit")
        view = Gui.ActiveDocument.ActiveView
        shots = os.path.join(OUT, "renders")
        os.makedirs(shots, exist_ok=True)
        for tag, fn in (("iso", view.viewIsometric), ("top", view.viewTop),
                        ("front", view.viewFront), ("left", view.viewLeft)):
            fn()
            view.fitAll()
            view.saveImage(os.path.join(shots, f"base_{tag}.png"), 1600, 1100, "White")
        # underside
        view.viewBottom()
        view.fitAll()
        view.saveImage(os.path.join(shots, "base_bottom.png"), 1600, 1100, "White")
        view.viewIsometric()
        view.fitAll()

    doc.saveAs(os.path.join(OUT, "robot_base.FCStd"))
    print("\nSaved:", os.path.join(OUT, "robot_base.FCStd"))

    if App.GuiUp and os.environ.get("ROBOT_BASE_EXIT") == "1":
        os._exit(0)


main()

#!/usr/bin/env python3
"""Make the ROS robot model (meshes and URDF) from the final CAD.

    freecadcmd make_urdf.py          (AppImage: freecad freecadcmd make_urdf.py)

Reads robot_v4_low_base.step, sorts its named parts into links and writes, in src/myrobot_description:
    meshes/robot_base/*.stl
    urdf/robot/robot_base_cad.xacro   body, wheels, casters, IMU and lidar frames
    urdf/robot/gripper_cad.xacro      lift, wrist with the vacuum head, side arms, Grail fork

The design itself is made in the folder robot_v4_low_base. If that folder sits next to this repository,
its STEP file, FreeCAD file and pictures are copied here first, so one run brings everything up to date.

CAD axes: x forward, y left, z up, mm. 0 = floor under the middle of the wheel axle = base_footprint.
"""
import math, os, shutil, sys
import FreeCAD as App, Import, MeshPart, Part
V = App.Vector

HERE = os.path.dirname(os.path.abspath(__file__))
STEP = os.path.join(HERE, "robot_v4_low_base.step")
DESIGN = os.path.normpath(os.path.join(HERE, "../../../robot_v4_low_base"))
PACKAGE = os.path.normpath(os.path.join(HERE, "../../src/myrobot_description"))
MESHES = os.path.join(PACKAGE, "meshes/robot_base")
PICTURES = ("1_robot_parked", "2_holding_3_boxes", "3_turning_the_boxes", "5_base_from_below_four_casters")

# ---- What the STEP file does not say (mm) ---------------------------------------------------------
GRIP_X = 161.0                      # near face of the boxes when the cups hold them
LIDAR_BEAM = (33.2, 3.2, 405.0)     # axis of the turning head, middle of its window
IMU = (0.0, 0.0, 123.0)             # NOT in the CAD: free spot on the deck, right above the wheel axle
LIFT, FORK = 105.0, 317.0           # travel. At 317 the Grail foot is high enough for the roof flaps to close
PARKED = 180.0                      # arm angle in the STEP file. 0 = closed on the boxes
# name: effort (N or N.m), speed (m/s or rad/s). Estimates from data sheets
POWER = {"lift": (50, .04), "wrist": (.9, 6), "arm": (.9, 6), "fork": (10, .05)}

# Bought parts, kg. Estimates: weigh yours. The other parts are weighed by volume, see mass()
MASS = {"JGB37": .200, "Motor bracket": .025, "Drive wheel hub": .035, "Drive wheel tyre": .027, "Flange coupling": .012,
        "Caster CY": .030, "LiFePO4": .500, "BTS7960": .066, "Step-down": .020, "Raspberry": .050, "Pico": .060,
        "Vacuum pump": .060, "Vent valve": .020, "NEMA": .280, "N20": .012, "MG996R": .055, "RPLIDAR": .170,
        "Emergency": .060, "Distance": .003, "Camera Module": .004, "Suction": .0027, "Hose elbow": .003, "Motor driver L298N": .030, "Vacuum sensors": .012}
COLOUR = {"wood": (.80, .66, .42), "grey": (.62, .63, .66), "black": (.12, .12, .13), "green": (.25, .65, .35), "orange": (.95, .55, .10)}

# Simple shapes for collisions, mm: box = x, x, y, y, z, z. both = that box and its mirror image on the right side.
# post = middle of a 45 degree corner. The front is left open where the head turns
BODY = [("box", (-150, 126, -118, 118, 7, 327)), ("box", (-118, 118, -150, 150, 7, 327)),
        ("post", (125, 125)), ("post", (125, -125)), ("post", (-125, 125)), ("post", (-125, -125)),
        ("box", (-153, -150, -71, 71, 285, 325)),                                                  # strip behind the rear panel
        ("box", (126, 150, -101, 101, 14, 63)), ("both", (126, 150, 101, 118, 14, 327)),        # front panel: low, sides
        ("both", (48, 131, 150, 173.2, 13, 57)), ("both", (64, 121.5, 150, 172.5, 290.6, 321)),   # arm servo and top bracket
        ("box", (94.5, 126, -72, 72, 305, 347.8)), ("box", (-64, -32, 16, 49, 305, 347)),       # camera, belt idler
        ("box", (-19.4, 79.4, -49.4, 49.4, 305, 430)), ("box", (-106.6, -63.4, 72.4, 115.6, 305, 333))]     # lidar mast, emergency stop


def is_panel(n): return (n in ("Deck", "Roof") or n.startswith("Base plate") or "panel" in n) and "flap" not in n


def link_of(n):
    if n == "Graal": return None                                     # the trophy on the roof is not a robot part
    if n == "Graal fork": return "grail_fork_link"
    if n.startswith("Caster CY-15A, "): return n[15:].replace(" ", "_") + "_caster_wheel_link"
    for side in ("left", "right"):
        if n.startswith(("Drive wheel", "Flange coupling")) and n.endswith(side): return side + "_wheel_link"
        if n in [p + side for p in ("Side arm, ", "Arm rubber pads, ", "Servo horn disc, arm ", "Steel pin 5 x 30, arm ")]: return side + "_arm_link"
    if n == "Servo horn disc" or n.startswith(("Wrist hub", "Vacuum head", "Suction cup", "Head rubber rail", "Hose elbow")): return "head_link"
    if n == "MG996R servo" or n.startswith(("Front lift carriage", "Linear bearing", "Ball bearing 6806", "Lead screw nut")): return "lift_link"
    return "base_link"


def mass(n, s):
    for k, m in MASS.items():
        if n.startswith(k): return m
    litres = s.Volume*1e-6
    if is_panel(n) or n.startswith("Vacuum head"): return litres*.68  # plywood
    if "rubber" in n: return litres*1.2
    if n.startswith("20x20"): return s.BoundBox.ZLength*1e-3*.45      # aluminium profile, 0.45 kg/m
    if any(k in n for k in ("rod", "pin", "screw", "coupler", "bearing", "LM8UU", "nut", "pulley", "horn")): return litres*6.5
    if n.startswith("Corner bracket"): return litres*2.7
    return litres*1.27*.6                                             # printed PETG, about 60 % filled


# ---- XML ------------------------------------------------------------------------------------------
def num(v):
    t = ("%.5f" % v).rstrip("0").rstrip(".")
    return "0" if t == "-0" else t
def metres(p): return " ".join(num(c/1000) for c in p)


def inertial(items):
    """items: (shape in link axes, kg). Every part counts as solid with an even density"""
    solids = [(q, m/sum(o.Volume for o in s.Solids)) for s, m in items for q in s.Solids]
    total = sum(q.Volume*k for q, k in solids); c = V(0, 0, 0)
    for q, k in solids: c += q.CenterOfMass*(q.Volume*k/total)
    J = [[0.0]*3 for _ in range(3)]
    for q, k in solids:
        d = q.CenterOfMass-c; A = q.MatrixOfInertia.A
        for i in range(3):
            for j in range(3): J[i][j] += k*A[4*i+j] + q.Volume*k*((d.dot(d) if i == j else 0)-d[i]*d[j])
    v = lambda i, j: "%.4e" % (J[i][j]*1e-6) if abs(J[i][j]) > 1e-6 else "0"
    return total, ('    <inertial>\n      <origin xyz="%s"/>\n      <mass value="%.4f"/>\n'
                   '      <inertia ixx="%s" ixy="%s" ixz="%s" iyy="%s" iyz="%s" izz="%s"/>\n    </inertial>\n'
                   % (metres(c), total, v(0, 0), v(0, 1), v(0, 2), v(1, 1), v(1, 2), v(2, 2)))


def visual(file, colour, rpy=""):
    return ('    <visual>%s\n      <geometry><mesh filename="package://myrobot_description/meshes/robot_base/%s.stl" scale="0.001 0.001 0.001"/></geometry>\n'
            '      <material name="%s"/>\n    </visual>\n' % (rpy and '\n      <origin xyz="0 0 0" rpy="%s"/>' % rpy, file, colour))


def collision(shape, at, rpy=""):
    return ('    <collision>\n      <origin xyz="%s"%s/>\n      <geometry><%s/></geometry>\n    </collision>\n'
            % (metres(at), rpy and ' rpy="%s"' % rpy, shape))


def box(b, o):
    x0, x1, y0, y1, z0, z1 = b
    return collision('box size="%s"' % metres((x1-x0, y1-y0, z1-z0)), ((x0+x1)/2-o[0], (y0+y1)/2-o[1], (z0+z1)/2-o[2]))


def body_shapes(o):
    r = ""
    for kind, p in BODY:
        if kind == "box": r += box(p, o)
        if kind == "both": r += box(p, o) + box((p[0], p[1], -p[3], -p[2], p[4], p[5]), o)
        if kind == "post": r += collision('box size="%s"' % metres((25.4, 43, 320)), (p[0]-o[0], p[1]-o[1], 167-o[2]), "0 0 %s" % num(math.copysign(math.pi/4, p[0]*p[1])))
    return r


def joint(name, parent, child, kind="fixed", axis=None, upper=None, power=None, start="0"):
    """kind prismatic or revolute: a gripper joint, which moves only if the xacro property "movable" is true"""
    o = V(*ORIGIN[child])-V(*ORIGIN[parent]) if parent in ORIGIN else V(*ORIGIN[child])
    grip = kind in ("prismatic", "revolute")
    r = '  <joint name="%s" type="%s">\n    <parent link="%s"/>\n    <child link="%s"/>\n' % (name, "${'%s' if movable else 'fixed'}" % kind if grip else kind, parent, child)
    r += '    <origin xyz="%s" rpy="0 0 %s"/>\n' % (metres(o), "${0 if movable else %s}" % start if start != "0" else "0")
    if axis: r += '    <axis xyz="%s"/>\n' % axis
    if grip: r += '    <limit lower="0" upper="%s" effort="%s" velocity="%s"/>\n' % (upper, *power)
    return r + "  </joint>\n\n"


def frame(name): return '  <link name="%s"/>\n\n' % name


# ---- Read the CAD ---------------------------------------------------------------------------------
if os.path.isdir(DESIGN):
    for kind in ("step", "FCStd"): shutil.copyfile(DESIGN + "/assembly/robot_v4_low_base." + kind, HERE + "/robot_v4_low_base." + kind)
    os.makedirs(HERE + "/renders", exist_ok=True)
    for p in PICTURES: shutil.copyfile(DESIGN + "/renders/%s.png" % p, HERE + "/renders/%s.png" % p)
doc = App.newDocument("robot"); Import.insert(STEP, doc.Name)
parts = {o.Label: o.Shape for o in doc.Objects if o.TypeId == "Part::Feature" and o.Shape.Solids}
links = {}
for n in parts:
    if link_of(n): links.setdefault(link_of(n), []).append(n)

centre = lambda n: parts[n].BoundBox.Center
tyre = parts["Drive wheel tyre, silicone, left"].BoundBox
radius, axle, wheel_y = tyre.ZLength/2, tyre.Center.z, tyre.Center.y
wrist_z = centre("Ball bearing 6806").z
hinge = centre("Steel pin 5 x 30, arm left")
ORIGIN = {"base_link": (0, 0, axle), "left_wheel_link": (0, wheel_y, axle), "right_wheel_link": (0, -wheel_y, axle),
          "lift_link": (hinge.x, 0, wrist_z), "head_link": (parts["Vacuum head spacer"].BoundBox.XMin, 0, wrist_z), "grip_link": (GRIP_X, 0, wrist_z),
          "left_arm_link": (hinge.x, hinge.y, wrist_z), "right_arm_link": (hinge.x, -hinge.y, wrist_z),
          "grail_fork_link": (centre("Graal").x, 0, 0), "imu_link": IMU, "laser_link": LIDAR_BEAM}
casters = sorted(k for k in links if "caster" in k)
for k in casters:                                                    # origin = middle of the ball
    ball = min(parts[links[k][0]].Solids, key=lambda q: q.BoundBox.YLength).BoundBox
    ORIGIN[k] = tuple(ball.Center); ball_r = ball.ZLength/2


def local(n, link):
    """the part in its link's own axes, with the joint at 0"""
    s = parts[n].copy(); o = V(*ORIGIN[link])
    if "arm" in link: s.rotate(o, V(0, 0, 1), -PARKED)
    return s.translated(-o)


# ---- Write the meshes and the links ---------------------------------------------------------------
for f in os.listdir(MESHES) if os.path.isdir(MESHES) else []: os.remove(os.path.join(MESHES, f))
os.makedirs(MESHES, exist_ok=True)
stats = {}


def write_mesh(file, link, pick=lambda n: True):
    c = Part.makeCompound([local(n, link) for n in links[link] if pick(n)])
    m = MeshPart.meshFromShape(Shape=c, LinearDeflection=.4, AngularDeflection=.8)
    m.write(os.path.join(MESHES, file + ".stl")); stats[file] = m.CountFacets


def link(name, looks, shapes):
    """looks: (mesh file, colour, which parts). shapes: collision XML"""
    r = '  <link name="%s">\n' % name
    for file, colour, *pick in looks: write_mesh(file, name, *pick); r += visual(file, colour)
    total, xml = inertial([(local(n, name), mass(n, parts[n])) for n in links[name]]); stats[name] = total
    return r + shapes + xml + "  </link>\n\n"


def outline(name, pick=lambda n: True):
    b = App.BoundBox()
    for n in links[name]:
        if pick(n): b.add(local(n, name).BoundBox)
    return box((b.XMin, b.XMax, b.YMin, b.YMax, b.ZMin, b.ZMax), (0, 0, 0))


HEAD = """<?xml version="1.0"?>
<!--
  Made from the CAD by cad/robot_base/make_urdf.py. Do not edit by hand: change the CAD and run it again.
  %s
  Masses of bought parts are estimates (MASS in the script).
-->
<robot xmlns:xacro="http://www.ros.org/wiki/xacro">

"""
wheel_shape = collision('cylinder radius="%s" length="%s"' % (num(radius/1000), num(tyre.YLength/1000)), (0, 0, 0), "%s 0 0" % num(math.pi/2))
base = HEAD % "base_footprint is on the floor in the middle between the drive wheels, base_link is at axle height."
base += "".join('  <material name="%s"><color rgba="%.2f %.2f %.2f 1"/></material>\n' % (k, *c) for k, c in COLOUR.items()) + "\n"
base += frame("base_footprint")
base += link("base_link", [("body_panels", "wood", is_panel), ("body_parts", "grey", lambda n: not is_panel(n))], body_shapes(ORIGIN["base_link"]))
base += joint("base_joint", "base_footprint", "base_link")
for side in ("left", "right"):
    base += link(side + "_wheel_link", [(side + "_wheel", "black")], wheel_shape)
    base += joint(side + "_wheel_joint", "base_link", side + "_wheel_link", "continuous", "0 1 0")
write_mesh("caster", "front_left_caster_wheel_link")
for k in casters:                                                    # one mesh for all: the rear casters are turned 90 degrees
    total, xml = inertial([(local(n, k), mass(n, parts[n])) for n in links[k]]); stats[k] = total
    base += '  <link name="%s">\n' % k + visual("caster", "black", "0 0 %s" % num(math.pi/2) if k.startswith("rear") else "")
    base += collision('sphere radius="%s"' % num(ball_r/1000), (0, 0, 0)) + xml + "  </link>\n\n" + joint(k.replace("_link", "_joint"), "base_link", k)
base += "  <!-- The IMU board is not in the CAD. This is a free spot on the deck: put it there, x forward, or change IMU in the script -->\n"
base += frame("imu_link") + joint("imu_joint", "base_link", "imu_link")
base += "  <!-- Lidar beam. Set the turn about z when the lidar driver is added -->\n"
base += frame("laser_link") + joint("laser_joint", "base_link", "laser_link") + "</robot>\n"

grip = HEAD % "Zero: lift down, head upright, arms closed on the boxes, fork down. Start pose: the same with the arms parked (pi)."
grip += link("lift_link", [("lift", "grey")], outline("lift_link", lambda n: n.startswith("Front lift carriage")))
grip += joint("lift_joint", "base_link", "lift_link", "prismatic", "0 0 1", num(LIFT/1000), POWER["lift"])
grip += link("head_link", [("head", "wood", lambda n: n.startswith("Vacuum head")), ("head_cups", "orange", lambda n: "Suction" in n),
                           ("head_parts", "grey", lambda n: not n.startswith(("Vacuum head", "Suction")))],
             outline("head_link", lambda n: n.startswith(("Vacuum head", "Head rubber rail"))))
grip += joint("wrist_joint", "lift_link", "head_link", "revolute", "1 0 0", "${pi}", POWER["wrist"])
grip += "  <!-- Middle of the three boxes, on the face that the cups hold -->\n"
grip += frame("grip_link") + joint("grip_joint", "head_link", "grip_link")
for side, axis in (("left", "0 0 1"), ("right", "0 0 -1")):
    k = side + "_arm_link"
    grip += link(k, [(side + "_arm", "green")], outline(k, lambda n: n.startswith("Side arm")))
    grip += joint(side + "_arm_joint", "base_link", k, "revolute", axis, "${pi}", POWER["arm"], "pi")
grip += link("grail_fork_link", [("grail_fork", "green")], outline("grail_fork_link"))
grip += joint("grail_fork_joint", "base_link", "grail_fork_link", "prismatic", "0 0 1", num(FORK/1000), POWER["fork"]) + "</robot>\n"

for file, text in (("robot_base_cad", base), ("gripper_cad", grip)):
    with open(os.path.join(PACKAGE, "urdf/robot", file + ".xacro"), "w") as f: f.write(text)

print("# %d parts in %d links, Grail left out" % (sum(map(len, links.values())), len(links)))
print("# wheel radius %.4f m, wheel distance %.4f m" % (radius/1000, 2*wheel_y/1000))
for k, v in stats.items(): print("# %-32s %s" % (k, "%d triangles" % v if isinstance(v, int) else "%.3f kg" % v))
print("# total %.2f kg" % sum(v for v in stats.values() if isinstance(v, float)))
sys.stdout.flush(); os._exit(0)

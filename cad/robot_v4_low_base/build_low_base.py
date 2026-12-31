#!/usr/bin/env python3
"""Robot v4 on a LOW base plate, with the vacuum head and the two side arms that hold, carry and turn three boxes.

    freecad freecadcmd build_low_base.py

Self-contained: reads only source/ and simple_wheels/.
Axes: x forward, y left, z up, mm. 0 = floor under the middle of the wheel axle.
Everything from the deck up keeps its v4 height, so lift, camera and Grail travel do not change.
STAGE=check, arms, turn, gate or export runs one part only, so they can run at the same time.
"""
import math, os, sys
import FreeCAD as App, Part, Import, Mesh, MeshPart
V = App.Vector
OUT = os.path.dirname(os.path.abspath(__file__))
SRC = OUT + "/source/"
HEAD = SRC + "robot_front_head_alone.step"

# ---- PARAMETERS -------------------------------------------------------------
Z_AXLE = 33.0            # 66 mm wheel
SHAFT_ABOVE_BRACKET = 19.95   # MEASURE on the real bracket: sets the plate height
PLATE_T = 6.0
PT = Z_AXLE - SHAFT_ABOVE_BRACKET; PB = PT - PLATE_T
CASTER_H, CASTER_FLANGE_Z = 21.0, 20.0        # CY-15A, ball down
REAR_GAP = 0.8           # rear balls above the floor: see tests/stability_sim.py, layout C
FRONT_CASTERS = [(112.0, 75.0), (112.0, -75.0)]; REAR_CASTERS = [(-100.0, 75.0), (-100.0, -75.0)]
BATT_X0 = -17.5
BTS_L, BTS_R = (38.0, 92.0), (-74.0, -108.0)  # min corners
PUMPS = [(27.0, 41.0), (27.0, -68.0), (27.0, -96.0)]
# vacuum head
AX = 165.0                       # wrist axis at lift 0
PLY = 6.0                         # spacer, plate and the two layers of each rail: all cut from 6 mm plywood
HX0, HX1 = 133.0, 133.0+2*PLY     # back of the spacer (on the wrist hub) and front of the plate that holds the cups
RUBBER = 4.0                      # two layers of 2 mm rubber on the rails
CUP_H = 20.2                      # BOUGHT CUP, typical 20 mm bellows cup, height when free. MEASURE yours
STOP_X = HX1 + 2*PLY + RUBBER     # 161: the vacuum pulls the boxes back onto the rubber rails here
SQUEEZE = HX1 + CUP_H - STOP_X    # 4.2: how far the cups are pressed in. Keep 3 to 4.5 with your cup: change RUBBER
CUPS_Y, CUPS_Z = (-30.0, 30.0), (-67.0, 0.0, 70.0)   # from the wrist axis: 2 cups per box, one row per box
HEAD_LO, HEAD_HI, HEAD_W = -87.0, 78.0, 52.0         # plate outline from the wrist axis. A long lower end holds the bottom box better, but it turns inside the round notch of the front panel (radius 101)
ELBOW = 8.0                       # depth of the hose elbow behind the plate: 8 mm at most, or it hits the deck
CARRY, TURN, GATE = 15.0, 78.0, 104.0   # lift: driving with boxes, turning them, putting the top box on a gate
FORK_UP = 317.0                   # Grail fork travel: high enough for the roof flaps to close under the Grail
# side arms
PIV = (112.0, 163.0)             # hinge, left; the right side is mirrored
ZS = 48.5                        # servo ear plane
ZH0, ZH1 = ZS + 15.7, 290.0      # arm hub, bottom (on the servo disc) and top
TIP, GLUE, BACK = 80.0, 5.5, 11.0   # hinge to tip; face for the pads; flat back (print it on this face)
FINGERS = [(57.0, 105.0), (148.0, 197.0), (241.0, 290.0)]   # one per box, clear of the joints at lift 0 and CARRY
PADS_Z = [(58.5, 103.5), (150.0, 195.0), (243.0, 288.0)]; PAD_X0, PAD_W, PAD_H = 60.0, 14.0, 12.0   # hollow D seal
CONV = [(40.0, -146.0), (40.0, -123.0)]
WINDOW = (-59.0, -36.0, 27.0, 66.0)           # plate opening for the Grail motor

def box(x0, x1, y0, y1, z0, z1): return Part.makeBox(x1-x0, y1-y0, z1-z0, V(x0, y0, z0))
def cyl(x, y, d, z0=-20, z1=80): return Part.makeCylinder(d/2, z1-z0, V(x, y, z0))
def bb(s): return s.BoundBox
def at(s, x0, y0, z0): b = bb(s); return s.translated(V(x0-b.XMin, y0-b.YMin, z0-b.ZMin))
def my(s): return s.mirror(V(0, 0, 0), V(0, 1, 0))
def xcyl(y, z, d, x0, x1): return Part.makeCylinder(d/2, x1-x0, V(x0, y, z), V(1, 0, 0))
def ycyl(x, z, d, y0=140, y1=180): return Part.makeCylinder(d/2, y1-y0, V(x, y0, z), V(0, 1, 0))
def prism(pts, r, ax, lo, hi):
    """polygon with rounded corners (r: one radius or one per corner), extruded along ax from lo to hi.
    pts are (y, z) for ax x, (x, z) for ax y, (x, y) for ax z"""
    mk = {"x": lambda a, b: V(lo, a, b), "y": lambda a, b: V(a, lo, b), "z": lambda a, b: V(a, b, lo)}[ax]
    P = [mk(*p) for p in pts]; n = len(P); R = list(r) if isinstance(r, (list, tuple)) else [r]*n; T, E = [], []
    for i in range(n):
        b = P[i]; u = P[i-1]-b; w = P[(i+1) % n]-b; u.normalize(); w.normalize()
        if R[i] <= 0: T.append((b, None, b)); continue
        h = u.getAngle(w)/2; m = u+w; m.normalize(); d = R[i]/math.tan(h)
        T.append((b+u*d, b+m*(R[i]/math.sin(h)-R[i]), b+w*d))
    for i in range(n):
        a, m, e = T[i]; q = T[(i+1) % n][0]
        if m is not None: E.append(Part.Arc(a, m, e).toShape())
        if (q-e).Length > 1e-6: E.append(Part.makeLine(e, q))
    s = Part.Face(Part.Wire(E)).extrude({"x": V(hi-lo, 0, 0), "y": V(0, hi-lo, 0), "z": V(0, 0, hi-lo)}[ax])
    if s.Volume < 0: s.reverse()
    return s
def cut(s, ts):
    for t in ts: s = s.cut(t)
    return s
def load(path):
    d = App.newDocument("imp"); Import.insert(path, d.Name); d.recompute(); r = []
    for o in d.Objects:
        if o.isDerivedFrom("Part::Feature") and o.Shape.Solids:
            s = o.Shape.copy(); s.Placement = o.getGlobalPlacement(); r.append((o.Label, s))
    App.closeDocument(d.Name); return r

src = load(HEAD); S = {}
for n, s in src:
    while n in S: n += "_"
    S[n] = s
ORIG = dict(S)
parts, new = {}, []          # name -> shape ; names made or changed here
def put(n, s, made=True):
    parts[n] = s
    if made: new.append(n)

DROP = ("Base plate", "JGB37", "Motor bracket", "Caster leg", "Ball caster", "20x20 aluminium profile",
        "LiFePO4", "BTS7960", "Step-down", "Vacuum pump", "Graal motor mount", "Graal bay guide",
        "Corner bracket 20 5", "Gripper frame", "Slide", "Jaw", "Cam,", "Rubber strip", "Steel pin 3 mm", "Pinion", "Drive wheel",
        "MG996R servo (reused)", "Servo horn disc (reused)", "Side panel", "Rear panel", "Corner panel",
        "Front cup plate", "Suction cup", "Vent valve 12 V 4", "Vent valve 12 V 5")
for n, s in S.items():
    if not n.startswith(DROP) or n == "20x20 aluminium profile 5": put(n, s, False)

# ---- base plate: v4 outline, side tabs trimmed, all old holes closed ---------
raw = Part.read(SRC + "base_plate.step")
f = [f for f in raw.Faces if isinstance(f.Surface, Part.Plane) and abs(f.normalAt(0, 0).z) > .9][0]
p = Part.Face(f.OuterWire).extrude(V(0, 0, PLATE_T * (1 if abs(f.CenterOfMass.z-bb(raw).ZMin) < .1 else -1)))
p = p.translated(V(0, 0, PB - bb(p).ZMin))
a, c = 147.0, 118.8
octo = Part.Face(Part.makePolygon([V(x, y, PB) for x, y in
    [(a, c), (c, a), (-c, a), (-a, c), (-a, -c), (-c, -a), (c, -a), (a, -c), (a, c)]])).extrude(V(0, 0, PLATE_T))
p = p.common(octo)
H = [cyl(x*115, y*115, 5.5) for x in (1, -1) for y in (1, -1)] + [cyl(-27, 0, 5.5)]
BY1 = 119.0 + 12.0 - 18.55   # bracket outer face, from robot_base
BRK = [(x, sy*(BY1-d)) for x in (-15, 15) for d in (11.35, 35.35) for sy in (1, -1)]
H += [cyl(x, y, 3.4) for x, y in BRK]
for x, y in FRONT_CASTERS: H += [cyl(x, y, 30.5), cyl(x, y-20, 4.4), cyl(x, y+20, 4.4)]
for x, y in REAR_CASTERS: H += [cyl(x, y, 30.5), cyl(x-20, y, 4.4), cyl(x+20, y, 4.4)]
BTSH = [(x0+5+i, y0+5+j) for x0, y0 in (BTS_L, BTS_R) for i in (0, 40) for j in (0, 40)]
H += [cyl(x, y, 3.2) for x, y in BTSH]
GUIDE_H = [(-118, 51), (-76, 51), (-118, -51), (-76, -51)]
MOUNT_H = [(-29, 36), (-29, 50), (-52.5, 73), (-43.5, 73)]
H += [cyl(x, y, 3.4) for x, y in GUIDE_H + MOUNT_H]
H += [box(*WINDOW, -20, 80)]
H += [box(x, x+20, y0, y0+3.5, -20, 80) for x in (0, 62) for y0 in (-38.75, 35.25)]    # 2 battery straps
for x, y in PUMPS: H += [box(x+dx, x+dx+5, yy, yy+2.0, -20, 80) for dx in (12, 49) for yy in (y-1.0, y+26.0)]
CONVH = [(x+3.5, y+3) for x, y in CONV] + [(x+39.5, y+18) for x, y in CONV]
H += [cyl(x, y, 3.2) for x, y in CONVH]
ARM_FOOT = [(96.0, 138.0), (110.0, 138.0)]    # M4, the arm servo brackets stand on the base plate
H += [cyl(x, k*y, 4.4) for x, y in ARM_FOOT for k in (1, -1)]
plate = cut(p, H).removeSplitter(); put("Base plate, low", plate)

# ---- drive, from the team motor file -----------------------------------------
m, b = Part.read(SRC + "JGB37-520_motor_and_bracket.step").Solids
for nm, s in (("JGB37-520 gear motor", m), ("Motor bracket", b)):
    s = s.copy(); s.transformShape(App.Matrix(0, 0, -1, 0, -1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 0, 1))
    s = s.translated(V(0, BY1 - 64.35, Z_AXLE - 27.95)); put(nm + ", left", s); put(nm + ", right", my(s))

# ---- simple silicone wheels (simple_wheels/), tyre 20 wide centred on y = 132 -----------------
sys.path.insert(0, OUT + "/simple_wheels")
import importlib.util
_sp = importlib.util.spec_from_file_location("sw", OUT + "/simple_wheels/build_simple_wheels.py"); sw = importlib.util.module_from_spec(_sp); _sp.loader.exec_module(sw)
_h = sw.hub(sw.ROBOT)
for nm, s in (("Drive wheel hub", _h), ("Drive wheel tyre, silicone", sw.tyre(sw.ROBOT, _h)), ("Flange coupling 6 mm", sw.coupling())):
    s = s.copy(); s.rotate(V(0, 0, 0), V(1, 0, 0), 90); s = s.translated(V(0, 142, Z_AXLE)); put(nm + ", left", s); put(nm + ", right", my(s))

# ---- CY-15A casters + printed spacers ----------------------------------------
_c = sorted(Part.read(SRC + "cy15a_caster.step").Solids, key=lambda q: -q.Volume)[:3]     # the team's caster file: ball, housing, cup (its 40 small balls are left out)
cy = Part.makeCompound([q for q in _c if q.BoundBox.ZMax > 20.9 and q.BoundBox.XLength < 20] + [_c[[q.BoundBox.XLength > 40 for q in _c].index(True)].fuse(_c[[20 < q.BoundBox.XLength < 40 for q in _c].index(True)])]); cy.rotate(V(0, 0, CASTER_H/2), V(1, 0, 0), 180)
def spacer(t):
    s = box(-26, 26, -17, 17, 0, t); s = s.makeFillet(5, [e for e in s.Edges if abs(e.Vertexes[0].Z-e.Vertexes[-1].Z) > 1])
    return cut(s, [cyl(0, 0, 28.5), cyl(20, 0, 4.4), cyl(-20, 0, 4.4)])
tf, tr = CASTER_FLANGE_Z - PT, CASTER_FLANGE_Z + REAR_GAP - PT
def rot(s): s = s.copy(); s.rotate(V(0, 0, 0), V(0, 0, 1), 90); return s
for t, (x, y) in zip(("front left", "front right"), FRONT_CASTERS):
    put("Caster CY-15A, " + t, rot(cy).translated(V(x, y, 0)))
    put("Caster spacer, " + t, rot(spacer(tf)).translated(V(x, y, PT)))
for t, (x, y) in zip(("rear left", "rear right"), REAR_CASTERS):
    put("Caster CY-15A, " + t, cy.translated(V(x, y, REAR_GAP)))
    put("Caster spacer, " + t, spacer(tr).translated(V(x, y, PT)))

# ---- posts, longer --------------------------------------------------------------
for i, n in enumerate([n for n in ORIG if n.startswith("20x20 aluminium profile") and n != "20x20 aluminium profile 5"]):
    s = ORIG[n]; z0 = bb(s).ZMin
    face = [f for f in s.Faces if isinstance(f.Surface, Part.Plane) and abs(f.CenterOfMass.z-z0) < .01][0]
    q = face.extrude(V(0, 0, 299.0 - PT)); put("20x20 profile 286, %d" % (i+1), at(q, bb(s).XMin, bb(s).YMin, PT))
put("Corner bracket 20, Grail rail foot", at(ORIG["Corner bracket 20 5"], -38, -8.5, PT))

# ---- electronics and pneumatics on the plate ---------------------------------------
put("LiFePO4 battery", at(ORIG["LiFePO4 battery"], BATT_X0, -35.2, PT))
def bts():
    s = Part.read(SRC + "bts7960_driver.step")
    s = s.common(Part.makeBox(200, 200, 200, V(-100, -100, 4.9))).translated(V(0, 0, 20))
    s = s.fuse(box(-25, 25, -25, 25, 0, 25)).common(Part.makeBox(200, 200, 43, V(-100, -100, 0)))
    return cut(s, [cyl(x, y, 3.2) for x in (-20, 20) for y in (-20, 20)])
put("BTS7960 motor driver, left", at(bts(), *BTS_L, PT)); put("BTS7960 motor driver, right", at(bts(), *BTS_R, PT))
for i, (x, y) in enumerate(PUMPS): put("Vacuum pump 12 V, %d" % (i+1), at(ORIG["Vacuum pump 12 V"], x, y, PT))
for i, (x, y) in enumerate(CONV): put("Step-down converter 5 V, %d" % (i+1), at(ORIG["Step-down converter 5 V"], x, y, PT))

# ---- Grail motor mount and bay guides with feet on the low plate ---------------------
mt = ORIG["Graal motor mount"]
wz = 36.0
add = [box(-57, -54.1, 53.9, 80, PT, wz), box(-41.9, -39, 53.9, 80, PT, wz), box(-57, -39, 66.5, 80, PT, PT+4),
       box(-39.1, -24, 30, 56, PT, PT+4), box(-39.1, -24, 41.5, 44.5, PT, wz)]
for q in add: mt = mt.fuse(q)
mt = cut(mt, [cyl(x, y, 3.4) for x, y in MOUNT_H]).removeSplitter(); put("Graal motor mount, low", mt)
gl = ORIG["Graal bay guide"].common(box(-200, 0, 0, 100, 0, 62))
for x in (-118, -76): gl = gl.fuse(box(x-6, x+6, 43.5, 56, PT, PT+4))
gl = cut(gl, [cyl(x, 51, 3.4, PT-1, PT+30) for x in (-118, -76)]).removeSplitter()
put("Graal bay guide, low, left", gl); put("Graal bay guide, low, right", my(gl))

# ---- outer panels: close the slots of the old plate height (z 56..62) ----------------
for n, s in ORIG.items():
    if n.startswith(("Side panel", "Rear panel", "Corner panel")):
        b = bb(s)
        if n.startswith("Side"):   fill = [box(x-10.2, x+10.2, b.YMin, b.YMax, 55.8, 62.2) for x in (-85, 85)]
        elif n.startswith("Rear"): fill = [box(b.XMin, b.XMax, y-10.2, y+10.2, 55.8, 62.2) for y in (-75, 75)]
        else:
            z = Part.makeBox(16, 3, 6.4, V(-8, -1.5, 0)); sx, sy = (1 if b.Center.x > 0 else -1), (1 if b.Center.y > 0 else -1)
            z.rotate(V(0, 0, 0), V(0, 0, 1), -45 if sx*sy > 0 else 45)
            fc = max((f for f in s.Faces if isinstance(f.Surface, Part.Plane) and abs(f.normalAt(0, 0).z) < .1), key=lambda f: f.Area)
            d = sum(abs(v.X)+abs(v.Y) for v in s.Vertexes)/len(s.Vertexes)/2; fill = [z.translated(V(sx*d, sy*d, 55.8))]
        for q in fill: s = s.fuse(q)
        put(n, s.removeSplitter())

def l298n(x, y, z):
    s = box(x, x+43, y, y+43, z+5, z+6.6).fuse(box(x+10, x+33, y+27, y+42, z+6.6, z+30)).fuse(box(x+8, x+35, y, y+8, z+6.6, z+16))      # board, heat sink, terminals
    for a in (3, 40):
        for b in (3, 40): s = s.fuse(cyl(x+a, y+b, 6, z, z+5))
    for a in (0, 35): s = s.fuse(box(x+a, x+a+8, y+16, y+26, z+6.6, z+16))
    return cut(s, [cyl(x+a, y+b, 3, z-1, z+8) for a in (3, 40) for b in (3, 40)]).removeSplitter()
put("Motor driver L298N, Grail lift", l298n(-90, 97, PT)); put("Motor driver L298N, pumps and valves", l298n(-132, -103, 118))      # drill 3 mm holes, the board is the template

# ---- Grail lift, repaired: the old fork jammed under the arch of the rear panel -----------------
fk = ORIG["Graal fork"].cut(box(-140, -64.5, -40, 40, 0, 40)).fuse(box(-67.5, -64.5, -22, 25.5, 3, 29))         # wall 3 mm further back, no fillet
for k in (1, -1): fk = fk.fuse(prism([(-66, k*9.7), (-113, k*9.7), (-125, k*13.8), (-125, k*18.5), (-113, k*22.5), (-66, k*22.5)], 0, "z", 3, 13))
fk = cut(fk, [xcyl(y, 7, 2.5, -70, -57) for y in (6.5, -6.5)]).removeSplitter()                                 # two M3 grub screws push on the rail and level the prongs
put("Graal fork", fk)
put("Graal", ORIG["Graal"].translated(V(-2, 0, 0)))                                                              # where the new fork carries it
for n, k in (("One-way roof flap", 1), ("One-way roof flap 2", -1)):                                             # sloped ridge: it steers the Grail foot to the middle
    put(n, ORIG[n].cut(prism([(k*41.5, 305), (k*41.5, 311), (k*44.6, 311)], 0, "x", -150, -60)).removeSplitter())
STRIP_Z, STRIP_Y = (285.0, 325.0), 71.0
STRIP_H = [(60.0, 289.0), (66.0, 313.0)]                                                                         # M3, strip to rear panel
gate = parts.pop("Rear panel"); new.remove("Rear panel")
gate = cut(gate, [box(-151, -146, -52, 52, 0, 340)] + [xcyl(k*y, z, 3.4, -151, -146) for y, z in STRIP_H for k in (1, -1)])
halves = sorted(gate.Solids, key=lambda q: q.CenterOfMass.y)
assert len(halves) == 2
put("Rear panel, right", halves[0]); put("Rear panel, left", halves[1])
strip = box(-153, -150, -STRIP_Y, STRIP_Y, *STRIP_Z).cut(prism([(-150, STRIP_Z[0]-1), (-154, STRIP_Z[0]-1), (-150, STRIP_Z[0]+3)], 0, "y", -52, 52))
put("Rear panel strip", cut(strip, [xcyl(k*y, z, 3.4, -154, -149) for y, z in STRIP_H for k in (1, -1)]).removeSplitter())

# ---- vacuum head: takes, turns and releases the boxes ---------------------------------------
def outline(x0, x1): return prism([(-HEAD_W, AX+HEAD_LO), (HEAD_W, AX+HEAD_LO), (HEAD_W, AX+HEAD_HI), (-HEAD_W, AX+HEAD_HI)], 10, "x", x0, x1)
def rail_layer(x0, x1, k): return outline(x0, x1).common(box(x0, x1, min(k*43, k*HEAD_W), max(k*43, k*HEAD_W), 0, 400))
HUB_H = [(y, z) for y in (13.4, -13.4) for z in (13.4, -13.4)]                                                   # M3 x 16 into the wrist hub
HOSE_W = [(-48.0, -18.0), (18.0, 51.0)]                                                                          # windows beside the hub, for the hoses
def head_plate():
    s = outline(HX1-PLY, HX1).cut(xcyl(0, AX, 22, HX0, HX1+1))
    s = cut(s, [xcyl(y, AX+z, 5.3, HX0, HX1+1) for y in CUPS_Y for z in CUPS_Z] + [xcyl(y, AX+z, 3.4, HX0, HX1+1) for y, z in HUB_H])
    return cut(s, [prism([(k*19, AX+a), (k*40, AX+a), (k*40, AX+b), (k*19, AX+b)], 5, "x", HX0, HX1+1) for k in (1, -1) for a, b in HOSE_W]).removeSplitter()
def head_spacer(): return cut(xcyl(0, AX, 46, HX0, HX1-PLY), [xcyl(0, AX, 22, HX0-1, HX1)] + [xcyl(y, AX+z, 3.4, HX0-1, HX1) for y, z in HUB_H])
def cup(squeeze=0.0):
    """bought 20 mm bellows cup standing on x = 0, hollow M5 thread through the plate; squeeze = how far the vacuum has pulled it in"""
    k = (CUP_H-5-squeeze)/(CUP_H-5); lip = 9.05 + squeeze*.2
    P = [(-11, 1.25), (-11, 2.45), (0, 2.45), (0, 4), (4, 4), (4, 5.5), (9, 5.5), (11.5, 8.3), (12.3, 8.3), (14.4, 6), (15, 6), (CUP_H, lip), (CUP_H, lip-.6),
         (15.6, 4.8), (14.2, 4.6), (12.1, 7), (11.7, 7), (9.4, 4.3), (5, 4.3), (5, 1.25)]
    P = [V(x if x <= 5 else 5+(x-5)*k, r, 0) for x, r in P]
    s = Part.Face(Part.makePolygon(P + P[:1])).revolve(V(0, 0, 0), V(1, 0, 0), 360)
    if s.Volume < 0: s.reverse()
    return s
def elbow(up):
    """bought hose elbow with M5 inside, screwed on the cup from behind: it also clamps the cup to the plate"""
    P = [(0, 0), (1.9, 0), (1.9, 6), (2.6, 6), (1.9, 9), (2.6, 9), (1.8, 12), (0, 12)]
    b = Part.Face(Part.makePolygon([V(r, 0, z) for r, z in P + P[:1]])).revolve(V(0, 0, 0), V(0, 0, 1), 360)
    if b.Volume < 0: b.reverse()
    s = box(-ELBOW, 0, -4, 4, -4, 4).fuse(b.translated(V(-ELBOW/2, 0, 4))).cut(xcyl(0, 0, 4.9, -5.2, 1)).cut(Part.makeCylinder(1, 20, V(-ELBOW/2, 0, 0))).removeSplitter()
    if not up: s.rotate(V(0, 0, 0), V(1, 0, 0), 180)
    return s
ROWS = list(zip(("bottom", "middle", "top"), CUPS_Z))
put("Vacuum head plate", head_plate()); put("Vacuum head spacer", head_spacer())
for t, k in (("left", 1), ("right", -1)):
    put("Vacuum head rail, " + t, rail_layer(HX1, HX1+2*PLY, k)); put("Head rubber rail, " + t, rail_layer(HX1+2*PLY, STOP_X, k))
def cups(squeeze=0.0): return [("Suction cup 20 mm, %s box %d" % (b, i+1), cup(squeeze).translated(V(HX1, y, AX+z))) for b, z in ROWS for i, y in enumerate(CUPS_Y)]
for n, s in cups(): put(n, s)
for b, z in ROWS:                                                                                                # each hose starts toward the window next to it
    for i, y in enumerate(CUPS_Y): put("Hose elbow M5, %s box %d" % (b, i+1), elbow(b == "bottom").translated(V(HX1-PLY, y, AX+z)))
sb = box(-90, -76, 50, 104, 121, 122.6)                      # three vacuum sensors, in the place of the two valves that are no longer needed
for y in (59, 77, 95): sb = sb.fuse(box(-88, -78, y-4, y+4, 122.6, 128)).fuse(cyl(-83, y, 3, 128, 134))
for y in (52.5, 101.5): sb = sb.fuse(cyl(-83, y, 5, 118, 121))
put("Vacuum sensors, 3 on a board", sb)

# ---- side arms on the body: hold the boxes while the vacuum takes them, and again while driving -------
px, py = PIV
def arm():
    """closed position, hinge axis at (0, 0), arm along +x, boxes on the -y side"""
    s = Part.makeCylinder(9, ZH1-ZH0, V(0, 0, ZH0)).fuse(prism([(-8, 0), (8, 0), (8, BACK), (-4.5, BACK), (-8, 7.5)], 0, "z", ZH0, ZH1))
    (a0, a1), (b0, b1), (c0, c1) = FINGERS; w = 26.0
    s = s.fuse(prism([(0, ZH0), (41, ZH0), (45, a0), (TIP, a0), (TIP, a1), (w, a1), (w, b0), (TIP, b0), (TIP, b1), (w, b1), (w, c0), (TIP, c0), (TIP, c1), (0, c1)],
                     [0, 3, 3, 8, 8, 6, 6, 8, 8, 6, 6, 8, 8, 0], "y", GLUE, BACK))
    for z0, z1 in FINGERS: s = s.fuse(prism([(0, -9), (w, GLUE+.5), (0, GLUE+.5)], 0, "z", max(z0, ZH0), z1))
    s = s.cut(Part.makeCylinder(2.55, 23, V(0, 0, ZH1-22)))
    return cut(s, [Part.makeCylinder(1.25, 13, V(i*4.9, j*4.9, ZH0-1)) for i in (1, -1) for j in (1, -1)]).removeSplitter()
def pads():
    """hollow D-shaped rubber seal, 14 x 12 mm, one piece per box"""
    def d(o):
        x0, x1, y0, yc = PAD_X0+o, PAD_X0+PAD_W-o, GLUE-o, GLUE-PAD_H+PAD_W/2; xm, r = (x0+x1)/2, PAD_W/2-o
        return Part.Wire([Part.makeLine(V(x0, yc, 0), V(x0, y0, 0)), Part.makeLine(V(x0, y0, 0), V(x1, y0, 0)), Part.makeLine(V(x1, y0, 0), V(x1, yc, 0)), Part.Arc(V(x1, yc, 0), V(xm, yc-r, 0), V(x0, yc, 0)).toShape()])
    r = []
    for z0, z1 in PADS_Z:
        o, i = (Part.Face(d(k)).extrude(V(0, 0, z1-z0)) for k in (0, 2)); r.append(o.cut(i).translated(V(0, 0, z0)))
    return r
def pose(s, deg):
    s = s.copy(); s.rotate(V(0, 0, 0), V(0, 0, 1), deg); return s.translated(V(px, py, 0))
BOLT_LO = [(54, 38), (66, 38)]; BOLT_UP = [(72, 314), (104, 314)]   # M4 through the side panel
ZE = ZS-2.5; yo = py+10.2
hold = box(px-41, px+19, 150, 152.8, PT, ZE)                                                                    # wall on the side panel
for q in (box(px-41, px-31.5, 150, yo, PT, ZE), box(px+11.6, px+19, 150, yo, PT, ZE), box(px-41, px+19, 150, yo, PT, 18.4),   # ear blocks, floor
          box(89, 117.5, 127, 150.5, PT, 18.4), box(48, px-40, 150, 155, PT, ZE)): hold = hold.fuse(q)            # foot on the base plate, tab
hold = hold.removeSplitter()
hold = hold.makeFillet(3, [e for e in hold.Edges if len(e.Vertexes) == 2 and abs(e.Vertexes[0].X-e.Vertexes[1].X) < .01 and abs(e.Vertexes[0].Y-e.Vertexes[1].Y) < .01 and e.Length > 25 and abs(e.Vertexes[0].Y-yo) < .01 and min(abs(e.Vertexes[0].X-x) for x in (px-41, px+19)) < .01])
hold = cut(hold, [ycyl(x, z, 4.5) for x, z in BOLT_LO] + [cyl(x, y, 4.4) for x, y in ARM_FOOT]
           + [cyl(px+dx, py+dy, 3.2, ZS-18, ZS) for dx in (-34.9, 14.6) for dy in (-5, 5)]).removeSplitter()
ZB = ZH1 + .6                                                                                                   # the top bracket also keeps the arm down on the servo
bear = box(64, 118, 150, 154, ZB, 321).fuse(prism([(90, 150), (118, 150), (px+9.5, py), (px+9.5, py+9.5), (px-9.5, py+9.5), (px-9.5, py)], [0, 0, 4, 6, 6, 4], "z", ZB, ZB+6)).fuse(cyl(px, py, 16, ZB, 302))
for x in (px-9.5, px+2): bear = bear.fuse(Part.Face(Part.makePolygon([V(x, 153, ZB+5), V(x, 166, ZB+5), V(x, 153, 312), V(x, 153, ZB+5)])).extrude(V(4, 0, 0)))
bear = cut(bear, [ycyl(x, z, 4.5) for x, z in BOLT_UP] + [ycyl(x, z, 9.5, 154, 190) for x, z in BOLT_UP] + [cyl(px, py, 5.2, ZB-1, 299.5)]).removeSplitter()
servo = Part.read(SRC + "mg996r_servo.step").translated(V(px, py, ZS))
horn = Part.read(SRC + "servo_horn.step").translated(V(px, py, ZS+13.2))
PARK, READY = 180, 8
for side, fn in (("left", lambda s: s), ("right", my)):
    put("Side arm, " + side, fn(pose(arm(), PARK)))
    put("Arm rubber pads, " + side, fn(pose(Part.makeCompound(pads()), PARK)))
    put("Arm servo bracket, " + side, fn(hold)); put("Arm top bracket, " + side, fn(bear))
    put("MG996R servo, arm " + side, fn(servo)); put("Servo horn disc, arm " + side, fn(horn))
    put("Steel pin 5 x 30, arm " + side, fn(cyl(px, py, 5, 269, 299)))
SLOT = box(88.5, 118.2, 146, 151, 13, 18.8)                                                                     # the bracket foot goes through here
for n in ("Side panel (closed)", "Side panel (closed) 2"):
    k = 1 if bb(parts[n]).Center.y > 0 else -1; h = [ycyl(x, z, 4.5) for x, z in BOLT_LO + BOLT_UP] + [SLOT]
    parts[n] = cut(parts[n], h if k > 0 else [my(q) for q in h])
def boxes(lift=0.0, dy=0.0): return [box(STOP_X, STOP_X+110, dy-160, dy+160, 110*i+lift, 110*i+110+lift) for i in range(3)]
STAGE = os.environ.get("STAGE", "all")
def RUN(*k): return STAGE == "all" or STAGE in k

# ---- what moves with what, and the robot in any pose -------------------------------------------
def group(n):
    if n == "Servo horn disc" or n.startswith(("Wrist hub", "Vacuum head", "Suction cup", "Head rubber rail", "Hose elbow")): return "head"
    if n == "MG996R servo" or n.startswith(("Front lift carriage", "Linear bearing", "Ball bearing 6806", "Lead screw nut")): return "lift"
    for t in ("left", "right"):
        if n in ("Side arm, "+t, "Arm rubber pads, "+t, "Servo horn disc, arm "+t, "Steel pin 5 x 30, arm "+t): return t
    return "body"
def turned(s, lift, deg): s = s.translated(V(0, 0, lift)); s.rotate(V(0, 0, AX+lift), V(1, 0, 0), deg); return s     # + = right side goes down
def swung(s, side, deg):  # deg: 0 = closed on the boxes, 180 = parked
    k = 1 if side == "left" else -1; s = s.copy(); s.rotate(V(px, k*py, 0), V(0, 0, 1), k*(deg-PARK)); return s
def posed(lift=0, turn=0, left=PARK, right=PARK, squeeze=0.0):
    r = dict(parts)
    if squeeze: r.update(cups(squeeze))
    for n, s in r.items():
        g = group(n)
        if g == "head": r[n] = turned(s, lift, turn)
        elif g == "lift": r[n] = s.translated(V(0, 0, lift))
        elif g in ("left", "right"): r[n] = swung(s, g, left if g == "left" else right)
    return r

# ---- CHECKS ------------------------------------------------------------------------
def hull(P):
    P = sorted(set(P))
    def h(it):
        o = []
        for q in it:
            while len(o) > 1 and (o[-1][0]-o[-2][0])*(q[1]-o[-2][1])-(o[-1][1]-o[-2][1])*(q[0]-o[-2][0]) <= 0: o.pop()
            o.append(q)
        return o[:-1]
    return h(P) + h(P[::-1])
def log(*a): print("#", *a)
def flat(shapes): return [(round(q.x, 2), round(q.y, 2)) for s in shapes for q in s.tessellate(.3)[0]]
def length(P): P = hull(P); return sum(math.dist(P[i], P[i-1]) for i in range(len(P)))
def vol(a, b): return a.common(b).Volume if bb(a).intersect(bb(b)) else 0.0
G = {n: group(n) for n in parts}
if RUN("check"):
    log("parts", len(parts), "invalid", [n for n in parts if not parts[n].isValid()], "more than one solid", [(n, len(parts[n].Solids)) for n in new if len(parts[n].Solids) != 1])
    bad = 0; names = list(parts)
    for i, n in enumerate(names):
        for k in names[i+1:]:
            if n in new or k in new:
                v = vol(parts[n], parts[k])
                if v > 0.5: bad += 1; log("CLASH", n, "x", k, "%.1f" % v)
    log("clashes involving new or moved parts:", bad)
    low = sorted((round(min(v.z for v in s.tessellate(.1)[0]), 2), n) for n, s in parts.items())[:9]; log("lowest", low)
    log("highest", sorted((round(bb(s).ZMax, 1), n) for n, s in parts.items())[-6:])
if RUN("arms"):
    fork = parts["Graal fork"]
    grail = parts["Graal"].translated(V(0, 0, -305)); rest = [(n, s) for n, s in parts.items() if n not in ("Graal", "Graal fork", "GT2 belt") and not n.startswith("One-way roof flap")]
    for dz in list(range(0, int(FORK_UP), 10)) + [FORK_UP]:                                                      # the flaps swing out of the way
        for what, q in (("fork", fork.translated(V(0, 0, dz))), ("Grail", grail.translated(V(0, 0, max(0, dz-2))))):
            for n, s in rest:
                v = vol(q, s)
                if v > .5: log("GRAIL LIFT clash at", dz, what, n, "%.1f" % v)
    top = grail.translated(V(0, 0, FORK_UP-2)); log("Grail lift checked from 0 to %d; Grail rim to the strip behind it %.1f mm, fork inside the Grail %.1f mm3" % (FORK_UP, top.distToShape(parts["Rear panel strip"])[0], vol(top, fork.translated(V(0, 0, FORK_UP)))))
    body = flat([s for n, s in parts.items() if G[n] not in ("left", "right")])
    body = hull(body); A = {t: hull(flat([s for n, s in parts.items() if G[n] == t])) for t in ("left", "right")}
    def rot2(P, t, deg):
        k = 1 if t == "left" else -1; a = math.radians(k*(deg-PARK)); c, d = math.cos(a), math.sin(a)
        return [(px+(x-px)*c-(y-k*py)*d, k*py+(x-px)*d+(y-k*py)*c) for x, y in P]
    per = {(a, b): length(body + rot2(A["left"], "left", a) + rot2(A["right"], "right", b)) for a in range(0, 181, 5) for b in range(0, 181, 5)}
    w = max(per, key=per.get)
    log("perimeter: start %.1f (limit 1200), arms closed %.1f, worst of all arm positions %.1f at %s (limit 1400)" % (per[180, 180], per[0, 0], per[w], w))
    log("perimeter, start with the arms parked at 165 instead of 180: %.1f" % per[165, 165]); log("perimeter with three held boxes counted: %.1f" % length(body + rot2(A["left"], "left", 0) + rot2(A["right"], "right", 0) + flat(boxes())))
    fixed = [(n, s) for n, s in parts.items() if G[n] == "body"]; L0, L1 = boxes(0), boxes(CARRY)
    for a in (0, 2, 4, 6, 8, 15, 30, 60, 90, 120, 150, 170, 176, PARK):
        arm_, pad_ = swung(parts["Side arm, left"], "left", a), swung(parts["Arm rubber pads, left"], "left", a)
        c = [(n, round(v, 1)) for n, s in fixed for v in [vol(arm_, s)+vol(pad_, s)] if v > .01 and "arm left" not in n]
        f = lambda L: "%.1f" % sum(vol(arm_, q) for q in L) + " / pads " + str([round(vol(pad_, q)) for q in L])
        gap = min(arm_.distToShape(s)[0] for n, s in fixed if n.startswith(("Side panel (closed)", "Corner panel", "Front panel")) and bb(s).Center.y > -10)
        log("arm at %3d deg: clash with robot %s, gap to panels %.2f, plastic in boxes at lift 0: %s, at lift %d: %s" % (a, c or "none", gap, f(L0), CARRY, f(L1)))
if RUN("turn"):
    HD = [(n, s) for n, s in parts.items() if G[n] == "head"]; LG = [(n, s) for n, s in parts.items() if G[n] == "lift"]; BODY = [(n, s) for n, s in parts.items() if G[n] in ("body", "left", "right")]
    c = {}
    for a in range(0, 181, 10):
        for n, s in HD:
            q = turned(s, 0, a)
            for m, t in LG:
                v = vol(q, t)
                if v > .5 and not (n == "Servo horn disc" and m == "MG996R servo"): c[n, m] = round(max(v, c.get((n, m), 0)), 1)
    log("head turning in the lift carriage:", c or "no clash"); ALL = Part.makeCompound([s for n, s in HD])
    for lift in [int(q) for q in os.environ.get("LIFTS", "0,40,70,78,88,105").split(",")]:
        c = {}; zt = 0; zl = 999
        for n, s in LG:
            for m, t in BODY:
                v = vol(s.translated(V(0, 0, lift)), t)
                if v > .5 and "Lead screw" not in m and "Guide rod" not in m: c[n, m] = round(v, 1)
        for a in range(0, 181, 10):
            qa = turned(ALL, lift, a); zt = max(zt, max(p.z for p in qa.tessellate(.2)[0]))
            near = [(m, t) for m, t in BODY if vol(qa, t) > .01]                                                  # single parts only where the whole head touches
            for n, s in HD if near else []:
                q = turned(s, lift, a)
                for m, t in near:
                    v = vol(q, t)
                    if v > .01: c[n, m] = round(max(v, c.get((n, m), 0)), 1)
            if lift >= 70:
                for i, q in enumerate(boxes(0)):
                    q = turned(q, lift, a); zl = min(zl, min(v.Z for v in q.Vertexes))
                    for m, t in BODY:
                        v = vol(q, t)
                        if v > .01: c["box %d" % i, m] = round(v, 1)
        log("lift %3d, head turned 0-180: clashes %s, head top %.1f (limit 350)%s" % (lift, c or "none", zt, ", lowest box corner %.1f above the table" % zl if lift >= 70 else ""))
if RUN("gate"):
    R = posed(lift=GATE, squeeze=SQUEEZE); hd = [(n, s) for n, s in R.items() if G[n] in ("head", "lift")]
    log("gate, lift %d: head top %.1f (limit 350)" % (GATE, max(p.z for n, s in hd for p in s.tessellate(.2)[0])))
    P = [box(STOP_X, STOP_X+110, 55, 165, 0, 320), box(STOP_X, STOP_X+110, -165, -55, 0, 320)]; top = boxes(GATE)[2]
    log("  top box at z %.0f to %.0f, pillars 320 high; robot in pillars %.1f, robot in top box %.1f" % (bb(top).ZMin, bb(top).ZMax, sum(vol(s, q) for s in R.values() for q in P), sum(vol(s, top) for s in R.values())))
    for n, s in R.items():
        for q in P + [top]:
            if vol(s, q) > .1: log("  touches", n, round(vol(s, q), 1))
    for lift, dy in ((0, 0), (0, -5)):
        z = [bb(turned(q, lift, 90)) for q in boxes(0, dy)]; log("towers, turned 90, lift %d, boxes taken %d mm to the right: standing boxes at y %s, bottom %.1f mm above the table" % (lift, -dy, [(round(q.YMin), round(q.YMax)) for q in z], min(q.ZMin for q in z)))
    for lift, turn in ((0, 0), (CARRY, 0), (0, 90), (CARRY, 90)):
        R = posed(lift, turn, squeeze=SQUEEZE); W = [turned(q, lift, turn) for q in boxes(0)]
        c = [(n, round(v, 1)) for n, s in R.items() for v in [sum(vol(s, q) for q in W)] if v > .1]; log("three boxes held, lift %d, turned %d: robot inside a box: %s, top %.0f" % (lift, turn, c or "none", max(bb(q).ZMax for q in W)))
MASS = [("JGB37", .200), ("Motor bracket", .025), ("Drive wheel hub", .035), ("Drive wheel tyre", .027), ("Flange coupling", .012), ("Caster CY", .030), ("Ball caster", .012), ("LiFePO4", .500), ("BTS7960", .066), ("Motor driver L298N", .030),
        ("Step-down", .020), ("Raspberry", .050), ("Pico", .060), ("Vacuum pump", .060), ("Vent valve", .020), ("NEMA", .280), ("N20", .012), ("MG996R", .055),
        ("RPLIDAR", .170), ("Emergency", .060), ("Distance", .003), ("Camera Module", .004), ("Suction", .0027), ("Hose elbow", .003), ("Vacuum sensors", .012), ("Graal bay", None), ("Graal fork", None), ("Graal motor", None), ("Graal", .080)]
def mass(n, s):
    for k, m in MASS:
        if n.startswith(k) and m: return m
        if n.startswith(k): break
    v = s.Volume*1e-6
    if any(k in n for k in ("plate", "Deck", "Roof", "panel", "Vacuum head")) and "cup" not in n and "flap" not in n and n != "Panel": return v*.68
    if n.startswith("20x20"): return bb(s).ZLength*1e-3*.45
    if any(k in n for k in ("rod", "pin", "screw", "coupler", "bearing", "LM8UU", "nut", "pulley", "horn")): return v*6.5
    if n.startswith("Corner bracket"): return v*2.7
    return v*1.27*.6
def com(P, tag, casters):
    M = 0; c = V(0, 0, 0)
    for n, s in P.items():
        m = mass(n, s); q = V(0, 0, 0); vol = sum(o.Volume for o in s.Solids)
        for o in s.Solids: q += o.CenterOfMass*(o.Volume/vol)
        M += m; c += q*m
    c = c*(1/M); f, r = casters
    log("%s: mass %.2f kg, CoM x %.1f y %.1f z %.1f" % (tag, M, c.x, c.y, c.z))
    side = lambda A, B: abs((B[0]-A[0])*(c.y-A[1])-(B[1]-A[1])*(c.x-A[0]))/math.dist(A, B)
    for t, A, B in (("front corner", (f, 0), (0, 132)), ("back", (r, 75), (r, -75)), ("rear corner", (0, 132), (r, 75))):
        d = side(A, B); log("   tip over %-12s arm %.0f mm, angle %.1f deg, accel %.2f m/s2" % (t, d, math.degrees(math.atan(d/c.z)), 9.81*d/c.z))
    return M, c
ORIG = {n: s for n, s in ORIG.items() if not n.startswith("Drive wheel")} | {n: s for n, s in parts.items() if n.startswith("Drive wheel")}
if RUN("check"):
    com(ORIG, "v4 high base", (112, -100)); M, c = com(parts, "low base", (112, -100))
    A, B = (112, 75), (0, 132); d = abs((B[0]-A[0])*(c.y-A[1])-(B[1]-A[1])*(c.x-A[0]))/math.dist(A, B)
    log("   with two front casters: front corner arm %.0f mm, accel %.2f; straight ahead arm %.0f mm, accel %.2f m/s2" % (d, 9.81*d/c.z, 112-c.x, 9.81*(112-c.x)/c.z))
    for t, k in (("vacuum head", ("Vacuum head", "Suction", "Head rubber", "Hose elbow")), ("one arm with its servo and brackets", ("Side arm, left", "Arm rubber pads, left", "Arm servo bracket, left", "Arm top bracket, left", "MG996R servo, arm left", "Servo horn disc, arm left", "Steel pin 5 x 30, arm left"))):
        log("   %s: %.0f g" % (t, 1000*sum(mass(n, s) for n, s in parts.items() if n.startswith(k))))
if not RUN("export"): sys.stdout.flush(); os._exit(0)
# ---- EXPORT ---------------------------------------------------------------------------
for d in ("assembly", "parts/printed", "parts/laser_cut", "laser_dxf", "renders"): os.makedirs(OUT + "/" + d, exist_ok=True)
doc = App.newDocument("robot_v4_low_base"); objs = {}
def color(n):
    if n in ("Base plate, low",) or n in ("Deck", "Roof") or n.startswith("Vacuum head") or "panel" in n.lower() and "stand" not in n: return (.80, .66, .42)
    if n.startswith("Caster CY") or "tyre" in n or "BTS" in n: return (.12, .12, .13)
    if n.startswith(("Arm rubber", "Head rubber")): return (.1, .1, .1)
    if n.startswith("Box"): return (.78, .62, .42)
    if n.startswith("Hose elbow"): return (.85, .68, .25)
    if n.startswith("Drive wheel hub"): return (.85, .5, .15)
    if n.startswith(("Graal fork", "Side arm")): return (.25, .65, .35)
    if n.startswith(("Arm servo bracket", "Arm top bracket")): return (.15, .35, .68)
    if n.startswith(("Caster spacer", "Graal motor mount", "Graal bay")): return (.85, .25, .18)
    if "LiFePO4" in n or n == "Graal": return (.95, .75, .1)
    if "Camera" in n: return (.1, .55, .5)
    if any(k in n for k in ("Suction",)): return (.95, .55, .1)
    if any(k in n for k in ("Raspberry", "Pico", "L298N", "converter", "Vacuum sensors")): return (0, .45, .2)
    if any(k in n for k in ("frame", "Mast", "mast", "socket", "stand-off")): return (.15, .35, .68)
    if "ump" in n: return (.3, .5, .75)
    return (.62, .63, .66)
for n, s in parts.items():
    o = doc.addObject("Part::Feature", "P"); o.Label = n; o.Shape = s.copy(); objs[n] = o      # copy: equal parts keep their own names in the STEP
doc.recompute(); Import.export(list(objs.values()), OUT + "/assembly/robot_v4_low_base.step")
held = []                                                       # second file: three boxes held, ready to drive
for n, s in list(posed(CARRY, 0, 0, 0, SQUEEZE).items()) + [("Box, %s" % t, q) for t, q in zip(("bottom", "middle", "top"), boxes(CARRY))]:
    o = doc.addObject("Part::Feature", "H"); o.Label = n; o.Shape = s.copy(); held.append(o)
Import.export(held, OUT + "/assembly/robot_holding_3_boxes.step")
for o in held: doc.removeObject(o.Name)
slug = lambda n: n.lower().replace(",", "").replace(" ", "_")
X90, Y90 = V(1, 0, 0), V(0, 1, 0)                                # how the new parts lie on the printer
PRINT = [("Caster spacer, front left", None), ("Caster spacer, rear left", None), ("Graal motor mount, low", None), ("Graal bay guide, low, left", None), ("Graal bay guide, low, right", None),
         ("Graal fork", (V(0, 0, 1), 0)), ("One-way roof flap", (Y90, 90)), ("One-way roof flap 2", (Y90, 90)), ("Side arm, left", (X90, 90)), ("Side arm, right", (X90, -90)), ("Arm servo bracket, left", None), ("Arm servo bracket, right", None),
         ("Arm top bracket, left", (X90, 90)), ("Arm top bracket, right", (X90, -90))]
for n, turn_ in PRINT:
    fn = {"One-way roof flap": "graal_roof_flap_left", "One-way roof flap 2": "graal_roof_flap_right"}.get(n) or slug(n).replace("rear_left", "rear_x2").replace("front_left", "front_x2"); parts[n].exportStep(OUT + "/parts/printed/%s.step" % fn)
    q = parts[n].copy()
    if turn_: q.rotate(V(0, 0, 0), *turn_)
    if turn_: b_ = bb(q); q.translate(V(-b_.Center.x, -b_.Center.y, -b_.ZMin))
    MeshPart.meshFromShape(Shape=q, LinearDeflection=.05, AngularDeflection=.3).write(OUT + "/parts/printed/%s.stl" % fn)
for n, fn in (("Suction cup 20 mm, middle box 2", "suction_cup_20"), ("Hose elbow M5, bottom box 1", "hose_elbow_M5_4mm"), ("Vacuum sensors, 3 on a board", "vacuum_sensors_3"),
              ("Head rubber rail, left", "head_rubber_rail"), ("Caster CY-15A, front left", "cy15a_caster")): parts[n].exportStep(OUT + "/parts/bought/%s.step" % fn)
pads()[0].exportStep(OUT + "/parts/bought/arm_pad_D_seal_14x12.step")
parts["Side panel (closed)"].exportStep(OUT + "/parts/laser_cut/side_panel_x2.step"); Part.makeCompound([parts["Rear panel, left"], parts["Rear panel, right"]]).exportStep(OUT + "/parts/laser_cut/rear_panel_2_halves.step")
for n, fn in (("Rear panel strip", "rear_panel_strip"), ("Vacuum head plate", "vacuum_head_plate"), ("Vacuum head spacer", "vacuum_head_spacer")): parts[n].exportStep(OUT + "/parts/laser_cut/%s.step" % fn)
rail_layer(HX1, HX1+PLY, 1).exportStep(OUT + "/parts/laser_cut/vacuum_head_rail_layer_x4.step")
plate.exportStep(OUT + "/parts/laser_cut/base_plate_low.step")
import importDXF
def dxf(s, n, name, z):
    t = doc.addObject("Part::Feature", "T"); t.Shape = Part.Compound(s.slice(n, z)); 
    r = {2: None, 1: (V(1, 0, 0), -90), 0: (V(0, 1, 0), -90)}[[abs(n.x) > .5, abs(n.y) > .5, abs(n.z) > .5].index(True)]
    q = t.Shape.copy()
    if r: q.rotate(V(0, 0, 0), *r)
    q.translate(V(0, 0, -q.BoundBox.ZMin)); t.Shape = q
    importDXF.export([t], OUT + "/laser_dxf/" + name); doc.removeObject(t.Name)
dxf(plate, V(0, 0, 1), "base_plate_low_6mm_x1.dxf", PB+3)
dxf(parts["Side panel (closed)"], V(0, 1, 0), "side_panel_3mm_x2.dxf", 148.5)
dxf(Part.makeCompound([parts["Rear panel, left"], parts["Rear panel, right"]]), V(1, 0, 0), "rear_panel_2_halves_3mm_x1.dxf", -148.5)
dxf(box(-153, -150, -STRIP_Y, STRIP_Y, *STRIP_Z).cut(Part.makeCompound([xcyl(k*y, z, 3.4, -154, -149) for y, z in STRIP_H for k in (1, -1)])), V(1, 0, 0), "rear_panel_strip_3mm_x1.dxf", -151.5)
dxf(parts["Vacuum head plate"], V(1, 0, 0), "vacuum_head_plate_6mm_x1.dxf", HX1-3)
dxf(parts["Vacuum head spacer"], V(1, 0, 0), "vacuum_head_spacer_6mm_x1.dxf", HX0+3)
dxf(rail_layer(HX1, HX1+PLY, 1), V(1, 0, 0), "vacuum_head_rail_6mm_x4.dxf", HX1+3)
if os.environ.get("MESH_DUMP"):       # triangles for the picture script
    import json
    J = []
    extra = [("Box %d" % (i+1), q) for i, q in enumerate(boxes(0))] + [("squeezed " + n, q) for n, q in cups(SQUEEZE)]
    for n, q in list(parts.items()) + extra:
        v, tr = q.tessellate(.3); J.append((n, color(n.replace("squeezed ", "")), [tuple(p) for p in v], tr, G.get(n, "box" if n.startswith("Box") else "head")))
    json.dump(J, open(os.environ["MESH_DUMP"], "w"))
doc.saveAs(OUT + "/assembly/robot_v4_low_base.FCStd"); log("saved")
sys.stdout.flush()

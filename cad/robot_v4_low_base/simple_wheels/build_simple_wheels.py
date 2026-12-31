#!/usr/bin/env python3
"""Simple silicone wheels: printed hub + open mould (base, ring, one bolt). No lid, vents or syringe.
    freecad freecadcmd build_simple_wheels.py
Part frame: wheel axis = z, z = 0 is the OUTER face of the wheel (it lies on the mould base)."""
import math, os
import FreeCAD as App, Part, MeshPart
V = App.Vector; OUT = os.path.dirname(os.path.abspath(__file__))
# D tyre diameter, w width, dh hub diameter, bolt = mould bolt
ROBOT = dict(tag="66", D=66.0, w=20.0, dh=54.0, slots=12, bolt=6.5,
             recess=24.0, web0=6.0, web1=12.0, pocket=24.0, pcd=16.0)   # 6 mm flange coupling: MEASURE yours
PAMI = dict(tag="41", D=41.0, w=16.0, dh=31.0, slots=8, bolt=None, shaft=3.15, flat=2.65)  # N20 D shaft
def cyl(d, z0, z1, x=0, y=0): return Part.makeCylinder(d/2, z1-z0, V(x, y, z0))
def hub(p):
    R, w = p["dh"]/2, p["w"]
    # V groove round the middle (45 deg sides): keeps the tyre from sliding off, no trapped air, no print support
    g = 3.0; prof = [(0, 0), (R, 0), (R, w/2-g-1), (R-g, w/2-1), (R-g, w/2+1), (R, w/2+g+1), (R, w), (0, w), (0, 0)]
    s = Part.Face(Part.makePolygon([V(a, 0, b) for a, b in prof])).revolve(V(0, 0, 0), V(0, 0, 1), 360)
    # dovetail slots along the axis, open at both ends: carry the motor torque
    d = 3.0; q = Part.Face(Part.makePolygon([V(R+1, -1.35, 0), V(R-d, -2.6, 0), V(R-d, 2.6, 0), V(R+1, 1.35, 0), V(R+1, -1.35, 0)])).extrude(V(0, 0, w))
    for i in range(p["slots"]):
        t = q.copy(); t.rotate(V(0, 0, 0), V(0, 0, 1), 360/p["slots"]*i); s = s.cut(t)
    if p["bolt"]:
        s = s.cut(cyl(p["recess"], -1, p["web0"])).cut(cyl(p["pocket"], p["web1"], w+1)).cut(cyl(p["bolt"], -1, w+1))
        for k in range(4):
            a = math.pi/4+k*math.pi/2; s = s.cut(cyl(3.4, -1, w+1, p["pcd"]/2*math.cos(a), p["pcd"]/2*math.sin(a)))
    else:
        b = cyl(p["shaft"], -1, w+1).common(Part.makeBox(9, 9, w+2, V(-9+p["flat"]-p["shaft"]/2, -4.5, -1))); s = s.cut(b)
    return s.removeSplitter()
def mould(p):
    D, w = p["D"]+0.1, p["w"]; step = 1.5
    base = cyl(D+16, -step-5, -step).fuse(cyl(D-.2, -step, 0))
    if p["bolt"]: base = base.fuse(cyl(p["recess"]-.3, 0, 4)).cut(cyl(p["bolt"], -20, 20)).cut(cyl(12.4, -20, -2))   # M6 bolt head sits inside the base
    else:
        pin = cyl(p["shaft"]-.25, 0, w-2); pin = pin.common(Part.makeBox(9, 9, w, V(-9+p["flat"]-p["shaft"]/2-.12, -4.5, 0))); base = base.fuse(pin)
    ring = cyl(D+12, -step, w).cut(cyl(D, -step-1, w+1))
    return base.removeSplitter(), ring
def tyre(p, h): return cyl(p["D"], 0, p["w"]).cut(Part.makeCompound([h, cyl(p["dh"]-6.2, -1, p["w"]+1)]))
def coupling():
    s = cyl(22, 12, 14).fuse(cyl(10, 14, 24)).cut(cyl(6, 0, 40))
    for k in range(4):
        a = math.pi/4+k*math.pi/2; s = s.cut(cyl(3, 0, 40, 8*math.cos(a), 8*math.sin(a)))
    return s
if __name__ in ("__main__", "build_simple_wheels"):
    for p in (ROBOT, PAMI):
        h = hub(p); b, r = mould(p); t = tyre(p, h); g = p["tag"]
        for n, s in (("hub", h), ("mould_base", b), ("mould_ring", r), ("tyre_silicone", t)):
            s.exportStep(OUT+"/%s_%s.step" % (n, g))
            if n != "tyre_silicone": MeshPart.meshFromShape(Shape=s, LinearDeflection=.03, AngularDeflection=.2).write(OUT+"/%s_%s.stl" % (n, g))
        clash = max(b.common(h).Volume, r.common(h).Volume, r.common(b).Volume, t.common(h).Volume)
        print("# %s: hub valid %s solids %d, base solids %d, tyre solids %d, clash %.2f, silicone %.1f cm3, thinnest hub wall under slots %.1f" %
              (g, h.isValid(), len(h.Solids), len(b.Solids), len(t.Solids), clash, t.Volume/1000, p["dh"]/2-3-(p.get("pocket") or p.get("shaft"))/2))
        # motor torque on the silicone behind the dovetails; lateral push on the V groove
        T = 1.0 if g == "66" else .15; n = p["slots"]; A = n*2.7*p["w"]
        print("#    shear in silicone at %.2f Nm: %.3f MPa (Shore 35A tears at about 2-4 MPa)" % (T, T*1000/(p["dh"]/2)/A))

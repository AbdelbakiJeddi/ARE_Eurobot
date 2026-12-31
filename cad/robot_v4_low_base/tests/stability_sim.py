#!/usr/bin/env python3
"""Rocking / wheel-slip simulation of the robot on its wheels and casters. No CAD or ROS needed.

Rigid body with 3 free motions (heave, roll, pitch) on one-sided spring-damper contacts.
The drive motion is imposed; inertia acts at the centre of mass (CoM). Units: SI.
ASSUMED, not measured: contact stiffness, damping, friction, masses. Use it to compare layouts.
"""
import math
G = 9.81
MU = 0.6                      # rubber on the table, assumed
K_W, K_C = 40e3, 150e3        # N/m tyre, caster + 6 mm plywood
ZETA = 0.15                   # low damping on purpose (worst case)
W = [(0.0, 0.132, 0.0, K_W, 1), (0.0, -0.132, 0.0, K_W, 1)]
def C(x, y, gap): return (x, y, gap/1000.0, K_C, 0)
LAYOUTS = {   # mass, CoM (x, y, z), contacts
 "A  v4 high base, 1 front + 2 rear":       (5.48, (.0199, .0026, .1488), W+[C(.112, 0, .8), C(-.1, .075, .8), C(-.1, -.075, .8)]),
 "B  low base, 1 front + 2 rear":           (5.82, (.0249, .0030, .1346), W+[C(.116, 0, 0), C(-.1, .075, .8), C(-.1, -.075, .8)]),
 "C  FINAL low, 2 front + 2 rear, gap 0.8": (5.86, (.0255, .0030, .1338), W+[C(.112, .075, 0), C(.112, -.075, 0), C(-.1, .075, .8), C(-.1, -.075, .8)]),
 "D  same, rear gap 0.3":                   (5.86, (.0255, .0030, .1338), W+[C(.112, .075, 0), C(.112, -.075, 0), C(-.1, .075, .3), C(-.1, -.075, .3)]),
}
WALL = (0.27, (.215, 0, .180))      # three boxes held by cups and arms, lifted 15 mm for driving

def add(m, c, m2, c2):
    M = m+m2; return M, tuple((a*m+b*m2)/M for a, b in zip(c, c2))

def smooth(t, T): u = min(max(t/T, 0), 1); return u*u*(3-2*u)
def trap(t, a, v, dist, j):
    """acceleration of a trapezoid profile; j = ramp time of the acceleration (0 = sudden)"""
    ta = v/a; tc = max(dist/v-ta, 0)
    def p(t0): 
        if j <= 0: return 1.0 if t0 <= t < t0+ta else 0.0
        return smooth(t-t0, j)-smooth(t-t0-ta, j)
    return a*(p(.3)-p(.3+ta+tc))
SC = {   # t -> (ax forward, ay left, angular accel), bump heights handled by 'bump'
 "drive 0.3 m/s, 0.2 m/s2 (now)":      (lambda t: (trap(t, .2, .3, .6, 0), 0, 0), 0),
 "drive 0.8 m/s, 1.0 m/s2, sudden":    (lambda t: (trap(t, 1., .8, 1.2, 0), 0, 0), 0),
 "drive 0.8 m/s, 1.0 m/s2, smooth":    (lambda t: (trap(t, 1., .8, 1.2, .15), 0, 0), 0),
 "drive 0.8 m/s, 2.0 m/s2, sudden":    (lambda t: (trap(t, 2., .8, 1.2, 0), 0, 0), 0),
 "curve: 1.0 m/s2 + 1.5 m/s2 sideways":(lambda t: (trap(t, 1., .8, 1.2, .15), 1.5*smooth(t-.6, .2)*(1-smooth(t-1.6, .2)), 0), 0),
 "0.5 mm table joint at 0.5 m/s":      (lambda t: (0, 0, 0), .0005),
 "1 mm table joint at 0.5 m/s":        (lambda t: (0, 0, 0), .001),
 "2 mm table joint at 0.5 m/s":        (lambda t: (0, 0, 0), .002),
 "emergency stop 4 m/s2":              (lambda t: (-4. if .5 <= t < .7 else 0, 0, 0), 0),
}
def run(layout, sc, wall=False, dt=5e-5, T=3.2):
    m, c, con = layout; prof, bump = sc
    if wall: m, c = add(m, c, *WALL)
    cx, cy, h = c
    Ix, Iy = m*(.10**2)+0, m*(.10**2)          # about CoM, box of about 0.3 x 0.3 x 0.3
    st = [[-.0004, 0., 0.], [0., 0., 0.]]      # z, roll, pitch(nose up +) and rates
    q, v = st
    meq = m/3
    rest = None; top = []; pit = []; rol = []; nmin = 1e9; lost = 0.; slip = 0.; n = int(T/dt); nset = int(.28/dt)
    for i in range(n):
        t = i*dt
        ax, ay, _ = prof(t)
        F = Mx = My = 0.; Nw = []
        for x, y, g, k, w in con:
            rx, ry = x-cx, y-cy
            pos = q[0]+q[1]*ry+q[2]*rx+g; vel = v[0]+v[1]*ry+v[2]*rx
            z = 0.
            if bump:                                    # 2 mm half-sine ridge, 20 mm long, crossed at 0.5 m/s
                s = .5*(t-.5)+x-.12
                if 0 < s < .02: z = bump*math.sin(math.pi*s/.02)
            d = z-pos; N = 0.
            if d > 0:
                N = max(k*d-2*ZETA*math.sqrt(k*meq)*vel, 0.)
            F += N; Mx += N*ry; My += N*rx
            if w: Nw.append(N)
        # friction forces at the floor accelerate the body: moments about the CoM = m*a*h
        Mx += m*ay*h; My += m*ax*h                      # accel forward -> nose up; accel left -> left side up
        A = (F/m-G, Mx/Ix, My/Iy)
        for j in range(3): v[j] += A[j]*dt; q[j] += v[j]*dt
        if i == nset: rest = list(q)
        if i > nset:
            top.append((q[2]-rest[2])*.43*1000); rol.append(math.degrees(q[1]-rest[1])); pit.append(math.degrees(q[2]-rest[2]))
            s = sum(Nw); nmin = min(nmin, min(Nw))
            if min(Nw) < .5: lost += dt
            if m*math.hypot(ax, ay) > MU*s: slip += dt
    amp = max(max(pit)-min(pit), max(rol)-min(rol))
    return dict(tilt=amp, top=amp*math.pi/180*430, nmin=nmin, lost=lost*1000, slip=slip*1000, fell=max(map(abs, pit+rol)) > 5)
def job(a):
    kind, wall, sn, ln, x = a
    if kind == "sc": return a, run(LAYOUTS[ln], SC[sn], wall)
    if kind == "acc": return a, run(LAYOUTS[ln], (lambda t: (trap(t, x, .8, 1.2, .15), 0, 0), 0), wall)
    m, c, con = LAYOUTS[ln]; return a, run((m, c, [(px, py, g, x if w else k, w) for px, py, g, k, w in con]), SC[sn], wall)
def line(ln, r): return "   %-42s tilt %.2f  mast %4.1f  Nmin %5.1f  lost %4.0f  slip %4.0f %s" % (ln, r["tilt"], r["top"], r["nmin"], r["lost"], r["slip"], "FALLS" if r["fell"] else "")
if __name__ == "__main__":
    from multiprocessing import Pool
    import os
    F = [l for l in LAYOUTS if "FINAL" in l][0]
    J = [("sc", w, s, l, 0) for w in (False, True) for s in SC for l in LAYOUTS]
    J += [("acc", w, "", F, a) for w in (False, True) for a in (.5, 1., 1.5, 2., 2.5, 3.)]
    J += [("tyre", True, "drive 0.8 m/s, 1.0 m/s2, smooth", F, k) for k in (15e3, 25e3, 40e3, 80e3)]
    with Pool(max(1, min(4, os.cpu_count()-1))) as p: R = p.map(job, J, 1)
    print("tilt = total rocking (deg); mast = movement of the mast top (mm); Nmin = lightest wheel load (N);")
    print("lost/slip = time a wheel is off the floor / traction is not enough (ms)")
    last = None
    for (k, w, s, l, x), r in R:
        if k == "sc" and (w, s) != last: print("\n[%s] %s" % ("3 boxes" if w else "empty", s)); last = (w, s)
        if k == "sc": print(line(l, r))
    print("\nFINAL layout, smooth start, 0.8 m/s, rising acceleration")
    for (k, w, s, l, x), r in R:
        if k == "acc": print(line("%s %.1f m/s2" % ("3 boxes" if w else "empty   ", x), r))
    print("\nFINAL layout, 3 boxes, 1.0 m/s2, softer or harder tyre")
    for (k, w, s, l, x), r in R:
        if k == "tyre": print(line("tyre %.0f N/mm" % (x/1000), r))

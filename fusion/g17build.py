"""Build stages for the G17 racer assembly. Run inside Fusion: import g17build; g17build.stage_xxx()."""
import adsk.core, adsk.fusion, math, json, importlib, os, re
import g17lib as G
importlib.reload(G)
from g17lib import Part, pt, vr, W, C, T_profile, T_profile_flipped, T_yaw, T_identity, matrix, yf

TAU = 2 * math.pi
frac = lambda v: v - math.floor(v)

# lateral stack (ycar), from design/src/params.py
Y = dict(G1=(2.1, 8.1), G3=(26.6, 32.6), G2=(58.0, 64.0), GR=(79.2, 85.2), D1=(2.6, 7.6), D3=(27.1, 32.1), D2=(58.5, 63.5), DR=(79.7, 84.7),
         MID=(54.0, 57.0), MOTOR=(35.3, 54.0))
YA, YB, YC = 15.7, 71.6, 43.65
IDLER = (24.78, 15.15)
NT = {'1': (13, 52), '2': (29, 36), '3': (47, 18), 'R': (17, 41)}

TH = {'R': 15.0, '1': 65.0, '2': 115.0, '3': 165.0}
TARGET = {'A': {'R': 0, '1': 4, '2': 0, '3': -4}, 'B': {'R': 4, '1': 0, '2': -4, '3': 0}}
ORDER = ['R', '1', '2', '3']
CAM_R0, CAM_R, CAM_X, CAM_Z, RAIL = 18.0, 27.0, -14.0, 36.0, (-19.0, 29.5)

CAM_B = 0.25                          # Rev E9: blend fraction of the trapezoidal-velocity law (was 0.15)
CAM_BETA = 28.0                       # Rev E9: cam angle used by one sleeve movement (was 24)
CAM_LEAVE, CAM_ARRIVE = 3.0, 19.0     # start of the leaving / arriving movement, measured from the previous detent (was 4 / 22)

def _blend(u, b=CAM_B):
    if u <= 0: return 0.0
    if u >= 1: return 1.0
    vm = 1 / (1 - b)
    if u < b: return 0.5 * vm / b * u * u
    if u > 1 - b: return 1 - 0.5 * vm / b * (1 - u) ** 2
    return 0.5 * vm * b + vm * (u - b)

def disp(sl, th):
    th = max(TH['R'], min(TH['3'], th))
    for i in range(3):
        a, b = ORDER[i], ORDER[i + 1]
        if TH[a] <= th <= TH[b]:
            u = th - TH[a]; sa, sb = TARGET[sl][a], TARGET[sl][b]
            if sa == sb: return float(sa)
            if abs(sa) > abs(sb): return sa + (sb - sa) * _blend((u - CAM_LEAVE) / CAM_BETA)
            return sa + (sb - sa) * _blend((u - CAM_ARRIVE) / CAM_BETA)
    return float(TARGET[sl]['3'])

def phases():
    ph = {}
    for k, (nd, nn) in NT.items():
        if k == 'R': continue
        pA = frac((math.pi) / (TAU / nd)); pB = frac(0.5 - pA)
        ph[k] = -(TAU / nn) * pB
    g1 = math.atan2(IDLER[1], IDLER[0] - C); pA = frac(g1 / (TAU / 17)); phI = g1 + math.pi - (TAU / 17) * frac(0.5 - pA)
    g2 = math.atan2(-IDLER[1], -IDLER[0]); pA2 = frac((g2 - phI) / (TAU / 17)); phN = g2 + math.pi - (TAU / 41) * frac(0.5 - pA2)
    ph['I'] = phI; ph['R'] = phN
    return ph

def dog_clocking():
    """Angle (deg) by which each driven gear's pocket / dog pattern is turned relative to its teeth, so that in the as-built pose
    (all joint values zero: sleeve A at phase 0, sleeve B at +60 deg) every gear is aligned with its sleeve at the same time.
    Fusion motion links are absolute relations, so a 1:1 'LOCK' link can only engage a gear whose dogs line up at joint value zero.
    Sleeve dogs sit at 30 + 120k deg, pockets at 90 + 120k (dogs fit with +-20 deg of play), G3 carries dogs that interleave with the sleeve's."""
    ph = {k: math.degrees(v) for k, v in phases().items()}
    wrap = lambda a: (a + 60.0) % 120.0 - 60.0
    return {'1': wrap(-60.0 - ph['1']), '2': wrap(60.0 - 60.0 - ph['2']), '3': wrap(-ph['3']), 'R': wrap(60.0 - 60.0 - ph['R'])}

def stage_params():
    d = G.des(); up = d.userParameters
    items = [('W_bay', '87.3 mm', 'inner width between side plates'), ('C_shafts', '32.6 mm', 'centre distance axle - input (32.5 + 0.1 backlash)'), ('module_m', '1 mm', 'gear module'),
             ('face_driven', '6 mm', ''), ('face_driver', '5 mm', ''), ('z1_driver', '13', '1st'), ('z1_driven', '52', '1st'), ('z2_driver', '29', '2nd'), ('z2_driven', '36', '2nd'),
             ('z3_driver', '47', '3rd'), ('z3_driven', '18', '3rd'), ('zR_driver', '17', 'reverse'), ('zR_idler', '17', 'reverse'), ('zR_driven', '41', 'reverse'),
             ('dog_height', '3 mm', ''), ('dog_clearance', '1 mm', ''), ('dog_stroke', '4 mm', ''), ('cam_r0', '18 mm', 'cam base radius'), ('cam_detent_step', '50 deg', 'R/1/2/3 at 15/65/115/165 deg'),
             ('wheelbase', '125 mm', ''), ('tyre_od', '67.2 mm', 'kit wheel, measured'), ('axle_hex_AF', '6.35 mm', '1/4 in hex bar'), ('plate_t', '3 mm', 'side plate thickness')]
    n = 0
    for name, expr, cm in items:
        if up.itemByName(name) is None:
            unit = 'mm' if 'mm' in expr else ('deg' if 'deg' in expr else '')
            up.add(name, adsk.core.ValueInput.createByString(expr), unit, cm); n += 1
    return {'params_added': n, 'total': up.count}

def _pockets(p, z_face, depth_signed, r0=6.9, r1=10.5, half_deg=40.0, n=3, start_deg=90.0):
    sk = p.sketch(z_face, 'dog pockets')
    for i in range(n):
        a = math.radians(start_deg + i * 360.0 / n)
        Part.sector(sk, r0, r1, a - math.radians(half_deg), a + math.radians(half_deg))
    p.extrude(sk, depth_signed, 'cut', 'all')

def _dogs(p, z_face, height_signed, r0=7.2, r1=10.2, half_deg=20.0, n=3, start_deg=90.0, op='join'):
    sk = p.sketch(z_face, 'dogs')
    for i in range(n):
        a = math.radians(start_deg + i * 360.0 / n)
        Part.sector(sk, r0, r1, a - math.radians(half_deg), a + math.radians(half_deg))
    p.extrude(sk, height_signed, op, 'all')

def _holes(p, z0, dist, pts, r):
    sk = p.sketch(z0, 'holes')
    for (x, y) in pts: Part.circle(sk, x, y, r)
    p.extrude(sk, dist, 'cut', 'all')

def _driven_gear_body(p, nn, x=0.0, boss=None, pockets=None, dogs=None, light=None, dog_deg=0.0):
    sk = p.sketch(0, 'gear outline'); G.gear_outline(sk, nn, 1.0, x)
    p.extrude(sk, 6.0, 'new', 'largest')
    if boss == 'left':
        s2 = p.sketch(0, 'thrust boss'); Part.circle(s2, 0, 0, 4.5); p.extrude(s2, -1.0, 'join', 'all')
    if boss == 'right':
        s2 = p.sketch(6.0, 'thrust boss'); Part.circle(s2, 0, 0, 4.5); p.extrude(s2, 1.0, 'join', 'all')
    if dogs == 'left': _dogs(p, 0.0, -3.3, start_deg=90.0 + dog_deg)
    if pockets == 'right': _pockets(p, 6.0, -3.3, start_deg=90.0 + dog_deg)
    if pockets == 'left': _pockets(p, 0.0, 3.3, start_deg=90.0 + dog_deg)
    if light:
        n, R, r = light
        _holes(p, 0.0, 6.0, [(R * math.cos(i * TAU / n + math.pi / n), R * math.sin(i * TAU / n + math.pi / n)) for i in range(n)], r)
    z0 = -1.0 if boss == 'left' else (-3.3 if dogs == 'left' else 0.0)
    _holes(p, z0, 12.0, [(0, 0)], 3.75)

def driven_gear(name, k, yr, x=0.0, boss=None, pockets=None, dogs=None, light=None, ph=0.0):
    p = Part(name, T_profile(yr[0], 0, 0, ph))
    _driven_gear_body(p, NT[k][1], x, boss, pockets, dogs, light, dog_deg=dog_clocking()[k])
    p.finish(name)
    return p

def stage_gears_driven():
    ph = phases()
    driven_gear('P03 G1 52T', '1', Y['G1'], x=-0.3, boss='left', pockets='right', light=(6, 17.5, 4.3), ph=ph['1'])
    driven_gear('P04 G2 36T', '2', Y['G2'], boss='left', pockets='right', ph=ph['2'])
    driven_gear('P05 G3 18T', '3', Y['G3'], dogs='left', ph=ph['3'])
    driven_gear('P06 GR 41T', 'R', Y['GR'], boss='right', pockets='left', light=(6, 14.6, 2.9), ph=ph['R'])
    return {'built': 4, 'phases_deg': {k: round(math.degrees(v), 2) for k, v in ph.items()}}

# =====================================================================================
# axle stack
# =====================================================================================
AXLE_NAME = 'M01 Rear axle (6061 Al hex 1-4 in)'          # Rev E3: aluminium instead of steel, same geometry (-21 g)

def stage_axle(gear='2'):
    a_, b_ = disp('A', TH[gear]), disp('B', TH[gear])
    ax_ph = phases()['R'] if gear == 'R' else 0.0          # whole axle group turns with the engaged gear's pocket phase
    phA = ax_ph + (math.radians(60) if gear == '1' else 0.0); phB = ax_ph + (math.radians(60) if gear in ('2', 'R') else 0.0)
    # M01 rear axle: local z = +ycar, origin at the start of the hex section (ycar 1.1)
    hexlen = W - 2.2
    p = Part(AXLE_NAME, T_profile(1.1, 0, 0, ax_ph))
    sk = p.sketch(0, 'hex'); Part.hexagon(sk, 6.35); p.extrude(sk, hexlen, 'new', 'all')
    for z0, sgn in ((0.0, -1), (hexlen, +1)):
        s1 = p.sketch(z0, 'journal'); Part.circle(s1, 0, 0, 3.0); p.extrude(s1, sgn * 6.5, 'join', 'all')
        s2 = p.sketch(z0 + sgn * 6.5, 'wheel seat'); Part.double_d(s2, 5.35, 3.6, rot90=True); p.extrude(s2, sgn * 20.0, 'join', 'all')
        s3 = p.sketch(z0 + sgn * 26.5, 'M2 tap drill'); Part.circle(s3, 0, 0, 0.8); p.extrude(s3, -sgn * 6.0, 'cut', 'all')
    p.finish('M01 Rear axle')
    # B01 bearings (flange toward the inside of the bay)
    b = Part('B01 Flanged bearing F686ZZ', T_profile(0.0))
    s = b.sketch(0, 'body'); Part.circle(s, 0, 0, 6.5); b.extrude(s, -3.9, 'new', 'all')
    s = b.sketch(0, 'flange'); Part.circle(s, 0, 0, 7.5); b.extrude(s, 1.1, 'join', 'all')
    s = b.sketch(-3.9, 'bore'); Part.circle(s, 0, 0, 3.0); b.extrude(s, 5.0, 'cut', 'all')
    b.finish('F686ZZ')
    G.root().occurrences.addExistingComponent(b.comp, T_profile_flipped(W))
    # P08 dog sleeve (two identical)
    sl = Part('P08 Dog clutch sleeve', T_profile(YA - a_, 0, 0, phA))
    s = sl.sketch(-3.6, 'body'); Part.circle(s, 0, 0, 11.0); sl.extrude(s, 7.2, 'new', 'all')
    s = sl.sketch(-1.6, 'fork groove'); Part.circle(s, 0, 0, 8.0); Part.circle(s, 0, 0, 12.0); sl.extrude(s, 3.2, 'cut', 'largest')
    _dogs(sl, 3.6, 3.0, start_deg=30.0); _dogs(sl, -3.6, -3.0, start_deg=30.0)
    s = sl.sketch(-6.6, 'hex bore'); Part.hexagon(s, 11.25); sl.extrude(s, 13.2, 'cut', 'all')
    sl.finish('Dog sleeve')
    G.root().occurrences.addExistingComponent(sl.comp, T_profile(YB + b_, 0, 0, phB))
    # carriers and spacer
    for name, y0, L in (('P09 Hex carrier A', Y['G1'][1], 18.5), ('P10 Hex carrier B', Y['G2'][1], 15.2)):
        c = Part(name, T_profile(y0, 0, 0, ax_ph)); s = c.sketch(0, 'hex'); Part.hexagon(s, 11.0); Part.hexagon(s, 6.5); c.extrude(s, L, 'new', 'ring'); c.finish(name)
    sp = Part('P11 Axle spacer', T_profile(Y['G3'][1], 0, 0, ax_ph)); s = sp.sketch(0, 'tube'); Part.circle(s, 0, 0, 4.5); Part.hexagon(s, 6.5); sp.extrude(s, Y['G2'][0] - 1.0 - Y['G3'][1], 'new', 'ring'); sp.finish('Axle spacer')
    return {'axle_len': hexlen + 53.0, 'gear': gear}

# =====================================================================================
# input clusters + idler
# =====================================================================================
def _gear_stage(p, z0, n, x, b, op):
    sk = p.sketch(z0, 'gear %dT' % n); G.gear_outline(sk, n, 1.0, x); p.extrude(sk, b, op, 'largest')

def stage_input():
    ph = phases()
    # P01 left cluster: ycar 0.5 .. 32.5
    p = Part('P01 Input cluster L (13T+47T)', T_profile(0.5, C, 0.0, 0.0))
    s = p.sketch(0, 'end boss'); Part.circle(s, 0, 0, 4.0); p.extrude(s, 2.1, 'new', 'all')
    _gear_stage(p, 2.1, 13, 0.3, 5.0, 'join')
    s = p.sketch(7.1, 'neck'); Part.circle(s, 0, 0, 4.5); p.extrude(s, 1.5, 'join', 'all')
    s = p.sketch(8.6, 'core'); Part.circle(s, 0, 0, 5.0); p.extrude(s, 18.0, 'join', 'all')
    _gear_stage(p, 26.6, 47, 0.0, 5.0, 'join')
    s = p.sketch(31.6, 'motor-side boss'); Part.circle(s, 0, 0, 5.5); p.extrude(s, 0.4, 'join', 'all')
    _holes(p, 26.6, 5.0, [(14.5 * math.cos(i * TAU / 6 + 0.3), 14.5 * math.sin(i * TAU / 6 + 0.3)) for i in range(6)], 4.6)
    s = p.sketch(32.0, 'double-D socket'); Part.double_d(s, 5.45, 3.70); p.extrude(s, -6.2, 'cut', 'all')
    s = p.sketch(0, 'pin bore'); Part.circle(s, 0, 0, 1.45); p.extrude(s, 9.0, 'cut', 'all')
    p.finish('Input cluster L')
    # P02 right cluster: ycar 56.3 .. 86.8
    q = Part('P02 Input cluster R (29T+17T)', T_profile(56.3, C, 0.0, 0.0))
    s = q.sketch(0, 'through boss'); Part.circle(s, 0, 0, 5.5); q.extrude(s, 2.2, 'new', 'all')
    _gear_stage(q, 2.2, 29, 0.0, 5.0, 'join')
    s = q.sketch(7.2, 'core'); Part.circle(s, 0, 0, 5.0); q.extrude(s, 16.2, 'join', 'all')
    _gear_stage(q, 23.4, 17, 0.0, 5.0, 'join')
    s = q.sketch(28.4, 'end boss'); Part.circle(s, 0, 0, 4.0); q.extrude(s, 2.1, 'join', 'all')
    s = q.sketch(0, 'double-D socket'); Part.double_d(s, 5.45, 3.70); q.extrude(s, 6.5, 'cut', 'all')
    s = q.sketch(30.5, 'pin bore'); Part.circle(s, 0, 0, 1.45); q.extrude(s, -9.0, 'cut', 'all')
    q.finish('Input cluster R')
    # P07 idler
    i = Part('P07 Reverse idler 17T', T_profile(Y['DR'][0], IDLER[0], IDLER[1], ph['I']))
    _gear_stage(i, 0.0, 17, 0.0, 5.0, 'new'); _holes(i, 0.0, 5.0, [(0, 0)], 1.6); i.finish('Idler 17T')
    # H02 dowel pins 3 x 14 (cluster pivots)
    d = Part('H02 Cluster pivot pin 3x14', T_profile(-4.5, C, 0.0)); s = d.sketch(0, 'pin'); Part.circle(s, 0, 0, 1.5); d.extrude(s, 14.0, 'new', 'all'); d.finish('Dowel 3x14')
    G.root().occurrences.addExistingComponent(d.comp, T_profile(W - 9.5, C, 0.0))
    # H03 idler screw M3x16 + locknut (head outside the right plate)
    sc = Part('H03 Idler screw M3x16 + locknut', T_profile(W + 3.0 - 16.0, IDLER[0], IDLER[1]))
    s = sc.sketch(0, 'shank'); Part.circle(s, 0, 0, 1.5); sc.extrude(s, 16.0, 'new', 'all')
    s = sc.sketch(16.0, 'head'); Part.circle(s, 0, 0, 2.75); sc.extrude(s, 2.0, 'join', 'all')
    s = sc.sketch(Y['DR'][0] - 0.3 - 4.0 - (W + 3.0 - 16.0), 'locknut'); Part.hexagon(s, 5.5); sc.extrude(s, 4.0, 'join', 'all')
    sc.finish('M3x16 + locknut')
    return {'idler_phase_deg': round(math.degrees(ph['I']), 2)}

# =====================================================================================
# shift mechanism
# =====================================================================================
CAM_TAIL = 5.0            # Rev E9: the slots run 5 deg past the end detents (9 deg left only 0.46 mm of wall between the two slot ends at 12 o'clock)
CAM_HALF_W = 1.65         # slot half width: 1.5 pin radius + 0.15 clearance

def cam_segments(sl):
    """Centre line of one cam slot as (theta0, theta1, r0, r1) pieces: dwell arcs about the axis (r0 == r1) and CAM_BETA-degree transitions."""
    segs = []; th = TH['R'] - CAM_TAIL
    for i in range(3):
        a, b = ORDER[i], ORDER[i + 1]; sa, sb = TARGET[sl][a], TARGET[sl][b]
        if sa == sb: continue
        w = (CAM_LEAVE, CAM_LEAVE + CAM_BETA) if abs(sa) > abs(sb) else (CAM_ARRIVE, CAM_ARRIVE + CAM_BETA)          # the leaving sleeve moves first, the arriving one second
        t0, t1 = TH[a] + w[0], TH[a] + w[1]
        segs += [(th, t0, CAM_R0 + sa, CAM_R0 + sa), (t0, t1, CAM_R0 + sa, CAM_R0 + sb)]; th = t1
    segs.append((th, TH['3'] + CAM_TAIL, CAM_R0 + TARGET[sl]['3'], CAM_R0 + TARGET[sl]['3']))
    return segs

def cam_points(sl, max_gap=8.0):
    """Cam angles of the fit points of one slot centre line: every transition at u = 0, 1/4, 1/2, 3/4, 1 (the quarter points are the knees
    of the motion law) and the dwell arcs divided into steps of at most max_gap degrees."""
    ths = []
    for (t0, t1, r0, r1) in cam_segments(sl):
        n = 4 if r0 != r1 else max(1, int(math.ceil((t1 - t0) / max_gap - 1e-9)))
        for k in range(n + 1):
            th = round(t0 + (t1 - t0) * k / n, 4)
            if not ths or th > ths[-1] + 1e-6: ths.append(th)
    return ths

def _slot(sk, sl, phi_deg, h=CAM_HALF_W, style='arcs', walls='mixed', step=3.0):
    """One cam slot, drawn the way a person draws it (same steps as design/cam_guide.html): construction circles and rays locate the
    points, the centre line goes through them (style 'arcs': true arcs for the dwells + a 5-point fitted spline per transition, tangent to
    the arcs, within 0.03 mm of the law; style 'spline': one spline through every point, dwell ripple up to 0.09 mm - not used), the
    centre line is offset by h to both sides and the ends are closed with two arcs.
    walls: 'offset'   both walls by Sketch > Offset - the hand method; right for printing, identical within 0.05 mm
           'computed' both walls as ONE spline each, through points offset along the normal of the exact law every 'step' degrees
           'mixed'    (default) outer wall by Offset, inner wall computed
    Why 'mixed': Fusion's contact solver (mouse-dragging the cam with the follower pins in a contact set) was mapped with camrig.py, rev E9.
      - an inner wall made of spline + arc faces stalls a pin that carries a motion link (fork follows pin) about three drive steps before
        the pin reaches the arc face, on every outward move; a single-face inner wall does not;
      - computed OUTER walls stall at sampling-dependent places as long as the pin ends inside the slot height (ours stop 0.2 mm below the
        top face so that the servo horn clears them); an offset outer wall does not.
      'mixed' passed every combination tried (inner sampling 1-4 deg, drive steps 0.25-2 deg, both directions, with the fork links).
    Disc-local coordinates (x = car X, y = car left); returns the centre-line curves."""
    sk.isComputeDeferred = False
    def xy(th, r=None):
        r = CAM_R0 + disp(sl, th) if r is None else r; psi = math.radians(phi_deg - th)
        return (r * math.sin(psi), -r * math.cos(psi))
    ARC, SPL, LIN, CIR, GC = sk.sketchCurves.sketchArcs, sk.sketchCurves.sketchFittedSplines, sk.sketchCurves.sketchLines, sk.sketchCurves.sketchCircles, sk.geometricConstraints
    segs = cam_segments(sl); rays = {}
    def ray(th):
        k = round(th, 3)
        if k not in rays:
            ln = LIN.addByTwoPoints(sk.originPoint, pt(*xy(th))); ln.isConstruction = True; ln.isFixed = True; rays[k] = ln
        return rays[k].endSketchPoint
    ths = cam_points(sl) if style == 'spline' else sorted(set(round(t0 + (t1 - t0) * k / 4.0, 4) for (t0, t1, r0, r1) in segs for k in (range(5) if r0 != r1 else (0, 4))))
    for r in sorted(set(round(math.hypot(*xy(th)), 4) for th in ths)):
        c = CIR.addByCenterRadius(sk.originPoint, r * G.MM); c.isConstruction = True; c.isFixed = True
    chain = []
    if style == 'spline':
        oc = adsk.core.ObjectCollection.create()
        for th in ths: oc.add(ray(th))
        chain.append(SPL.add(oc))
    else:
        arcs = {}
        for (t0, t1, r0, r1) in segs:
            if r0 != r1: continue
            a = ARC.addByCenterStartSweep(sk.originPoint, ray(t0), -math.radians(t1 - t0))          # theta grows clockwise in this frame
            far = a.endSketchPoint if a.startSketchPoint.geometry.distanceTo(ray(t0).geometry) < 1e-6 else a.startSketchPoint
            GC.addCoincident(far, ray(t1)); arcs[(t0, t1)] = a
        for (t0, t1, r0, r1) in segs:
            if r0 == r1: chain.append(arcs[(t0, t1)]); continue
            oc = adsk.core.ObjectCollection.create()
            for k in range(5): oc.add(ray(t0 + (t1 - t0) * k / 4.0))
            sp = SPL.add(oc)
            GC.addTangent(sp, [a for kk, a in arcs.items() if kk[1] == t0][0]); GC.addTangent(sp, [a for kk, a in arcs.items() if kk[0] == t1][0])
            chain.append(sp)
    for c in chain: c.isConstruction = True
    c0, c1 = xy(segs[0][0]), xy(segs[-1][1])
    def unit(a, b):
        tx, ty = b[0] - a[0], b[1] - a[1]; n = math.hypot(tx, ty); return tx / n, ty / n
    def offset_wall(r_dir):          # what a person does: Sketch > Offset of the centre line
        oc = adsk.core.ObjectCollection.create()
        for c in chain: oc.add(c)
        res = sk.offset(oc, pt(*xy(segs[0][0] + 4.0, r_dir)), h * G.MM)
        w = [e for i in range(res.count) for e in (res.item(i).startSketchPoint, res.item(i).endSketchPoint)]
        near = lambda p: min(w, key=lambda e: math.hypot(e.geometry.x / G.MM - p[0], e.geometry.y / G.MM - p[1]))
        return near(c0), near(c1)
    def computed_wall(side):         # the same parallel curve as ONE spline through points offset along the normal of the exact law (+1 = outer wall)
        n = int(round((segs[-1][1] - segs[0][0]) / step)); c = [xy(segs[0][0] + (segs[-1][1] - segs[0][0]) * i / n) for i in range(n + 1)]
        oc = adsk.core.ObjectCollection.create()
        for i in range(len(c)):
            tx, ty = unit(c[max(0, i - 1)], c[min(len(c) - 1, i + 1)]); oc.add(pt(c[i][0] - side * ty * h, c[i][1] + side * tx * h))
        sp = SPL.add(oc); return sp.startSketchPoint, sp.endSketchPoint
    kind = {'offset': ('offset', 'offset'), 'computed': ('computed', 'computed'), 'mixed': ('offset', 'computed'), 'mixed2': ('computed', 'offset')}[walls]
    outer = offset_wall(CAM_R0 + 12.0) if kind[0] == 'offset' else computed_wall(+1.0)
    inner = offset_wall(CAM_R0 - 12.0) if kind[1] == 'offset' else computed_wall(-1.0)
    ends = [(inner[0], outer[0]), (outer[1], inner[1])]
    t0 = unit(c0, xy(segs[0][0] + 0.01)); t1 = unit(xy(segs[-1][1] - 0.01), c1)
    ARC.addByThreePoints(ends[0][0], pt(c0[0] - t0[0] * h, c0[1] - t0[1] * h), ends[0][1])
    ARC.addByThreePoints(ends[1][0], pt(c1[0] + t1[0] * h, c1[1] + t1[1] * h), ends[1][1])
    return chain

def stage_shift(gear='2'):
    th = TH[gear]; a, b = disp('A', th), disp('B', th)
    # P12 cam disc (local z up, positioned at the current detent)
    p = Part('P12 Shift cam disc', T_yaw(CAM_X, YC, CAM_Z, th))
    s = p.sketch(0, 'disc'); Part.circle(s, 0, 0, CAM_R); p.extrude(s, 4.0, 'new', 'all')
    s = p.sketch(0, 'slot A'); _slot(s, 'A', 180.0); p.extrude(s, 4.0, 'cut', 'all')
    s = p.sketch(0, 'slot B'); _slot(s, 'B', 0.0); p.extrude(s, 4.0, 'cut', 'all')
    s = p.sketch(0, 'horn boss bore'); Part.circle(s, 0, 0, 3.8); p.extrude(s, 4.0, 'cut', 'all')
    s = p.sketch(0, 'relief for servo gear bump'); Part.circle(s, 0, 0, 9.0); p.extrude(s, 1.5, 'cut', 'all')
    s = p.sketch(4.0, 'horn screw pilots'); Part.circle(s, 8.5, 0, 0.5); Part.circle(s, -8.5, 0, 0.5); p.extrude(s, -3.0, 'cut', 'all')     # Rev G: 1.0 for M1.2 x 4 (horn arm holes are 1.2)
    p.finish('Shift cam disc')
    # forks (local frame = T_profile at the sleeve centre; origin on the axle axis)
    def fork(name, ys, d, side):
        # side=+1: hub and pin extend toward +ycar (fork A); -1: toward -ycar (fork B)
        f = Part(name, T_profile(ys + d))
        s = f.sketch(-1.5, 'blade'); Part.sector(s, 8.4, 13.0, math.radians(35), math.radians(215))
        Part.poly(s, [(-23.2, 28.0), (-14.8, 30.6), (-3.0, 12.6), (-11.9, 5.4)]); f.extrude(s, 3.0, 'new', 'all')
        z0 = -2.2 if side > 0 else -12.3
        s = f.sketch(z0, 'hub'); Part.circle(s, RAIL[0], RAIL[1], 4.5); f.extrude(s, 14.5, 'join', 'all')
        s = f.sketch(z0, 'rail bore'); Part.circle(s, RAIL[0], RAIL[1], 1.6); f.extrude(s, 14.5, 'cut', 'all')
        zp = side * 9.95
        f.cyl((CAM_X, 24.6, zp), (CAM_X, 35.6, zp), 3.5, 'join')
        f.cyl((CAM_X, 25.8, zp), (CAM_X, 35.7, zp), 1.45, 'cut')
        f.finish(name); return f
    fork('P13 Shift fork A', YA, -a, +1)      # sleeve A moves toward -ycar for positive travel
    fork('P14 Shift fork B', YB, +b, -1)
    # follower pins (vertical dowels) and rails
    fp = Part('H04 Cam follower pin 3x14', T_yaw(CAM_X, YC - CAM_R0 - a, 25.8, 0)); s = fp.sketch(0, 'pin'); Part.circle(s, 0, 0, 1.5); fp.extrude(s, 14.0, 'new', 'all'); fp.finish('Dowel 3x14')
    G.root().occurrences.addExistingComponent(fp.comp, T_yaw(CAM_X, YC + CAM_R0 + b, 25.8, 0))
    rl = Part('H01 Fork rail D3x41', T_profile(-4.3, RAIL[0], RAIL[1])); s = rl.sketch(0, 'rail'); Part.circle(s, 0, 0, 1.5); rl.extrude(s, 41.0, 'new', 'all'); rl.finish('Rail 3x41')
    G.root().occurrences.addExistingComponent(rl.comp, T_profile(W + 4.3 - 41.0, RAIL[0], RAIL[1]))
    return {'gear': gear, 'theta': th, 'sleeveA_mm': a, 'sleeveB_mm': b}

# =====================================================================================
# structure
# =====================================================================================
Z_SKID, Z_BELLY, Z_FLOOR0, Z_FLOOR1 = -29.6, -21.6, -21.6, -19.2
Z_PBELLY = -24.4          # lower edge of the side plates between the skid rails
Z_SKID_R = -30.6          # rear skid rail: 3 mm above ground (front stays at 4 mm) so the aluminium axle sees less tyre squash in the drop
L298_Y, L298_BOSS = 55.25, 4.5
WB, ROLLER_Z = 125.0, -18.6
H = W / 2.0

def side_plate(name, y0, inner_at_top, idler=False, usb=False):
    """Local x,y = car X,Z; local z = +ycar. inner_at_top: the bay-side face is at local z = 3 (left plate) else at z = 0 (right plate)."""
    p = Part(name, T_profile(y0))
    sk = p.sketch(0, 'plate outline')
    # Lower edge: 2.8 mm of plate below the floor-tab slots (closed slots carry the floor), skid rails 4 mm above ground.
    # Both skid rails and the rear corner are chamfered so nothing but the rollers and tyres meets a 15 deg ramp:
    # front corner clears the ramp by 2.6 mm when the rollers first touch it, rear skid end keeps 2.7 mm at full 15 deg pitch.
    Part.poly(sk, [(-46, 50), (143, 50), (143, -23.6), (132, Z_SKID), (111, Z_SKID), (103, Z_PBELLY), (20, Z_PBELLY), (12, Z_SKID_R), (-5, Z_SKID_R), (-22, Z_PBELLY), (-46, -17.0)])
    for w in ((46, -14, 104, 6), (46, 19, 100, 42), (106, 19, 138, 42), (-36, 6, -26, 44), (108, -12, 128, 4), (2, 24, 40, 42), (-38, -14, -14, 2)):
        Part.rrect(sk, w[0], w[1], w[2], w[3], 4.0)
    if usb: Part.rrect(sk, 85.5, 13.5, 100, 17.0, 1.2)
    for (x, z, r) in ((0, 0, 6.525), (C, 0, 1.55), (WB, ROLLER_Z, 1.6)) + tuple((x, z, 1.6) for (x, z) in PLATE_SCREWS): Part.circle(sk, x, z, r)
    if idler: Part.circle(sk, IDLER[0], IDLER[1], 1.6)
    for (x0, x1) in ((62, 78), (84, 100)): Part.rect(sk, x0, Z_FLOOR0, x1, Z_FLOOR1)
    for (x0, x1) in ((48, 64), (118, 134)): Part.rect(sk, x0, 11.5, x1, 13.5)
    p.extrude(sk, 3.0, 'new', 'largest')
    zo, sgn = (0.0, -1.0) if inner_at_top else (3.0, 1.0)      # outer face and outward direction
    zi = 3.0 if inner_at_top else 0.0
    for (x, z, r, h) in ((0, 0, 10.0, 2.0), (C, 0, 4.5, 2.0), (RAIL[0], RAIL[1], 4.0, 2.5)):
        s = p.sketch(zo, 'outer boss'); Part.circle(s, x, z, r); p.extrude(s, sgn * h, 'join', 'all')
    s = p.sketch(zo, 'bearing seat'); Part.circle(s, 0, 0, 6.525); p.extrude(s, sgn * 2.0, 'cut', 'all')
    s = p.sketch(zo, 'pin bore'); Part.circle(s, C, 0, 1.55); p.extrude(s, sgn * 2.0, 'cut', 'all')
    s = p.sketch(zi, 'rail socket'); Part.circle(s, RAIL[0], RAIL[1], 1.55); p.extrude(s, sgn * 4.5, 'cut', 'all')
    p.finish(name); return p

# lateral M3 screws through each side plate (X, Z): bridge posts x2, nose-cap ear, top-deck lug, hood lug
POST_X, POST_Z = -42.5, (12.0, 34.0)
NOSE_SCREW, DECK_LUG, HOOD_LUG = (137.0, 5.5), (103.0, 46.0), (128.0, 46.0)
PLATE_SCREWS = ((POST_X, POST_Z[0]), (POST_X, POST_Z[1]), NOSE_SCREW, DECK_LUG, HOOD_LUG)
PAD_C = (45.0, 0.0)                                   # centre of the strike pad / payload seat
_rb = 43.0 * math.sqrt(0.5)
TRAY_BOSS = tuple((PAD_C[0] + sx * _rb, PAD_C[1] + sy * _rb) for sx in (-1, 1) for sy in (1, -1))      # clamp-ring bosses, screws from under the deck
MOTOR_SCREW = (C + 20.4, 8.7)

def _lateral_pilots(p, x, z, depth=7.0, r=1.25):
    """Blind pilot holes for thread-forming M3 screws entering from both side plates."""
    p.cyl((x, yf(-0.5), z), (x, yf(depth), z), r, 'cut'); p.cyl((x, yf(W + 0.5), z), (x, yf(W - depth), z), r, 'cut')

def build_side_plates():
    side_plate('P16 Side plate L', -3.0, True, idler=False, usb=True)
    side_plate('P17 Side plate R', W, False, idler=True, usb=False)

def build_middle_plate():
    # P18 middle plate (motor mount), ycar 54..57; tabs key it into the floor, the electronics deck and the top deck
    m = Part('P18 Middle plate', T_profile(Y['MID'][0]))
    sk = m.sketch(0, 'outline')
    Part.poly(sk, [(14, Z_FLOOR1), (44, Z_FLOOR1), (44, Z_FLOOR0), (54, Z_FLOOR0), (54, Z_FLOOR1), (76, Z_FLOOR1), (76, Z_FLOOR0), (86, Z_FLOOR0), (86, Z_FLOOR1), (92, Z_FLOOR1),
                   (92, 11.5), (78, 11.5), (78, 13.5), (62, 13.5), (62, 11.5), (38, 11.5), (38, 50), (32, 50), (32, 52), (20, 52), (20, 50), (14, 50)])
    Part.rrect(sk, 19, 18, 33, 44, 3)
    Part.circle(sk, C, 0, 6.5); Part.circle(sk, MOTOR_SCREW[0], MOTOR_SCREW[1], 1.6); Part.circle(sk, MOTOR_SCREW[0], -MOTOR_SCREW[1], 1.6)
    Part.rrect(sk, 40.5, -3.2, 60.0, 3.2, 2.0); Part.rrect(sk, 61.0, -6.8, 88.0, 6.8, 3.0)
    m.extrude(sk, 3.0, 'new', 'largest'); m.finish('Middle plate')

def build_floor():
    f = Part('P19 Floor plate')
    sk = f.sketch(Z_FLOOR0, 'floor'); Part.rect(sk, 38, -H, 143, H)
    for (x0, c0, x1, c1) in ((56, 8, 88, 49), (46, 61, 88, 80), (100, 24, 132, 63)): Part.rrect(sk, x0, yf(c1), x1, yf(c0), 3.0)      # lightening windows
    for (x0, x1) in ((43.9, 54.1), (75.9, 86.1)): Part.rect(sk, x0, yf(57.1), x1, yf(53.9))                                        # middle-plate tab slots
    f.extrude(sk, 2.4, 'new', 'largest')
    for (x0, x1) in ((62, 78), (84, 100)):                     # tabs into the side-plate slots (edge only, so the windows stay open)
        for sgn in (1, -1):
            t0, t1 = sorted((sgn * (H - 0.5), sgn * (H + 3)))
            f.box(x0, t0, Z_FLOOR0, x1, t1, Z_FLOOR1, 'join')
    sk = f.sketch(Z_FLOOR0, 'slot for 47T gear'); Part.rect(sk, 38, yf(35.0), 51, yf(24.0)); f.extrude(sk, 2.4, 'cut', 'all')
    for sgn in (1, -1):
        e0, e1 = sorted((sgn * (H - 13.5), sgn * (H - 9.0))); n0, n1 = sorted((sgn * (H - 8.9), sgn * (H + 0.1)))
        f.box(WB - 17, n0, Z_FLOOR0 - 0.1, WB + 17, n1, Z_FLOOR1 + 0.1, 'cut')
        f.box(WB - 8, e0, Z_FLOOR1, WB + 8, e1, -9.0, 'join')
        f.cyl((WB, sgn * (H - 8.5), ROLLER_Z), (WB, sgn * (H - 14), ROLLER_Z), 1.3, 'cut')
    f.finish('Floor plate')

def build_edeck():
    e = Part('P20 Electronics deck')
    sk = e.sketch(11.5, 'deck'); Part.rect(sk, 40, -H, 143, H)
    Part.rrect(sk, 63, yf(31), 83, yf(5), 3.0); Part.rrect(sk, 114, -24, 131, 12, 3.0)            # lightening windows
    Part.rect(sk, 61.9, yf(57.1), 78.1, yf(53.9))                                                 # middle-plate tab slot
    Part.rect(sk, 49, yf(60.2), 57, yf(57.05))                                                    # relief for the upper motor-screw nut
    e.extrude(sk, 2.0, 'new', 'largest')
    for (x0, x1) in ((48, 64), (118, 134)):
        for sgn in (1, -1):
            t0, t1 = sorted((sgn * (H - 0.5), sgn * (H + 3)))
            e.box(x0, t0, 11.5, x1, t1, 13.5, 'join')
    sk = e.sketch(11.5, 'notch for 47T gear'); Part.rect(sk, 39.9, yf(33.6), 59.0, yf(25.6)); e.extrude(sk, 2.0, 'cut', 'all')
    sk = e.sketch(11.5, 'relief for the upper motor-screw head'); Part.rect(sk, 49.5, yf(35.7), 56.5, yf(33.5)); e.extrude(sk, 2.0, 'cut', 'all')
    sk = e.sketch(11.5, 'notch for 29T gear'); Part.rect(sk, 39.9, yf(65.0), 44.5, yf(57.0)); e.extrude(sk, 2.0, 'cut', 'all')
    sk = e.sketch(11.5, 'cable slot'); Part.rrect(sk, 96, -8, 110, 8, 3); e.extrude(sk, 2.0, 'cut', 'all')
    l298 = [(62.25 + sx * 18.4, yf(L298_Y) + sy * 18.4) for sx in (-1, 1) for sy in (-1, 1)]
    uno = [(89.21, 20.0), (137.51, 18.8), (122.21, -31.7), (93.81, -31.7)]
    for pts_, hgt in ((l298, L298_BOSS), (uno, 3.0)):
        sk = e.sketch(13.5, 'board bosses')
        for (x, y) in pts_: Part.circle(sk, x, y, 3.0)
        e.extrude(sk, hgt, 'join', 'all')
        sk = e.sketch(13.5 + hgt, 'pilot holes')
        for (x, y) in pts_: Part.circle(sk, x, y, 1.25)
        e.extrude(sk, -(hgt + 2.0), 'cut', 'all')
    e.finish('Electronics deck')

def build_topdeck():
    t = Part('P21 Top deck')
    sk = t.sketch(50.0, 'deck'); Part.rect(sk, -46, -H - 3, 112, H + 3)
    Part.rrect(sk, -38, -28, 0, 28, 4.0)                                  # window over the shift cam (also lightening)
    Part.rrect(sk, 88, -30, 108, 30, 4.0)                                 # vent over the motor driver
    Part.rect(sk, 19.9, yf(57.1), 32.1, yf(53.9))                         # middle-plate tower tab
    for yc_ in (3.0, W - 3.0): Part.circle(sk, POST_X, yf(yc_), 1.7)      # screws down into the bridge posts
    for (x, y) in TRAY_BOSS: Part.circle(sk, x, y, 1.7)                   # screws up into the pad clamp ring
    t.extrude(sk, 2.0, 'new', 'largest')
    for yc_ in (23.0, 80.0):
        t.box(16, yf(yc_ + 1.0), 44.0, 78, yf(yc_ - 1.0), 50.0, 'join')
    t.box(DECK_LUG[0] - 4, yf(4.2), 42.0, DECK_LUG[0] + 4, yf(0.2), 50.0, 'join'); t.box(DECK_LUG[0] - 4, yf(W - 0.2), 42.0, DECK_LUG[0] + 4, yf(W - 4.2), 50.0, 'join')
    _lateral_pilots(t, DECK_LUG[0], DECK_LUG[1], 5.0)
    t.finish('Top deck')

def build_tray_pad_hood():
    """Rev E2 (weights announced 2026-09-17: 1 kg = dia 52.15 x 71.2 + hook, 2 kg = dia 58.75 x 101.2, dropped masses come down a tube):
    round TPU pad dia 78 x 10 (47.8 cm3 < 50) whose top carries a two-step payload seat (dia 60 x 1.5 for the 2 kg, dia 53.5 x 3 for the 1 kg),
    held by a low clamp ring that stays 4.5 mm below the pad top so a falling cylinder can only meet TPU."""
    cx, cy = PAD_C
    pd = Part('P22 TPU strike pad')
    pd.cyl((cx, cy, 52.0), (cx, cy, 56.0), 39.0, 'new'); pd.cyl((cx, cy, 56.0), (cx, cy, 62.0), 37.0, 'join')
    pd.cyl((cx, cy, 60.5), (cx, cy, 62.1), 30.0, 'cut'); pd.cyl((cx, cy, 59.0), (cx, cy, 60.6), 26.75, 'cut')
    pd.finish('TPU pad')
    rg = Part('P26 Pad clamp ring')
    rg.cyl((cx, cy, 52.0), (cx, cy, 57.5), 41.0, 'new')
    for (x, y) in TRAY_BOSS: rg.cyl((x, y, 52.0), (x, y, 57.5), 3.5, 'join')
    rg.cyl((cx, cy, 51.9), (cx, cy, 56.0), 39.3, 'cut'); rg.cyl((cx, cy, 55.9), (cx, cy, 57.6), 37.4, 'cut')
    for (x, y) in TRAY_BOSS: rg.cyl((x, y, 51.9), (x, y, 56.5), 1.25, 'cut')
    rg.finish('Pad clamp ring')
    G.delete_occ('P26 Payload tray')
    hd = Part('P25 UNO hood'); hd.box(112, -H - 3, 50, 145.4, H + 3, 51.2, 'new')
    hd.box(HOOD_LUG[0] - 4, yf(4.2), 43.0, HOOD_LUG[0] + 4, yf(0.2), 50.0, 'join'); hd.box(HOOD_LUG[0] - 4, yf(W - 0.2), 43.0, HOOD_LUG[0] + 4, yf(W - 4.2), 50.0, 'join')
    _lateral_pilots(hd, HOOD_LUG[0], HOOD_LUG[1], 5.0)
    hd.finish('Hood')

def build_reference_payload(visible=False):
    """The announced 1 kg weight (dia 52.15 x 71.23 + 32 hook) standing in the payload seat. Reference only: hidden by default, not part of the car."""
    cx, cy = PAD_C; z0 = 59.0
    w = Part('REF Payload 1 kg (d52.15 x 71.2)')
    w.cyl((cx, cy, z0), (cx, cy, z0 + 58.0), 26.075, 'new'); w.cone((cx, cy, z0 + 58.0), 26.075, (cx, cy, z0 + 71.23), 2.0, 'join')
    w.cyl((cx, cy, z0 + 70.0), (cx, cy, z0 + 71.23 + 32.0), 1.6, 'join')
    w.finish('1 kg weight')
    w.occ.isLightBulbOn = visible
    return w

def build_bridge():
    b = Part('P15 Servo bridge')
    b.box(-46, -H, 2, -42, H, 50, 'new'); b.box(-47, yf(W - 7), 9, -41, yf(7), 35, 'cut')
    b.box(-46, yf(6.0), 2, -39, yf(0.0), 50, 'join'); b.box(-46, yf(W), 2, -39, yf(W - 6.0), 50, 'join')          # corner posts for the plate and deck screws
    for (y0, y1) in ((33.8, 36.8), (50.5, 53.5)): b.box(-42, yf(y1), 4, -6, yf(y0), 36, 'join')
    for (x0, x1) in ((-36, -30.9), (-7.1, -2)): b.box(x0, yf(50.5), 21.45, x1, yf(36.8), 25.45, 'join')
    b.cyl((RAIL[0], yf(33.0), RAIL[1]), (RAIL[0], yf(54.3), RAIL[1]), 1.55, 'cut')
    for x in (-32.9, -5.1): b.cyl((x, 0, 20.0), (x, 0, 26.0), 0.8, 'cut')
    for z in POST_Z: _lateral_pilots(b, POST_X, z, 8.0)
    for yc_ in (3.0, W - 3.0): b.cyl((POST_X, yf(yc_), 50.1), (POST_X, yf(yc_), 40.5), 1.25, 'cut')
    b.finish('Servo bridge')

def build_nose():
    n = Part('P23 Nose cap'); n.box(143, -H - 3, Z_BELLY, 145.4, H + 3, 13.5, 'new')
    n.box(131, yf(4.0), 0.5, 143, yf(0.0), 10.5, 'join'); n.box(131, yf(W), 0.5, 143, yf(W - 4.0), 10.5, 'join')         # ears between the side plates
    n.box(140.6, -20, -12, 143, 20, 0, 'join')                                                                           # battery stop
    _lateral_pilots(n, NOSE_SCREW[0], NOSE_SCREW[1], 5.0)
    n.finish('Nose cap')

ROLLER_W = 8.0            # Rev E3: roller 8 wide on two 683ZZ ball bearings (3 x 7 x 3), running on the M3 x 16 axle screw
def build_rollers():
    r = Part('P24 Front roller D30', T_profile(0.5, WB, ROLLER_Z)); s = r.sketch(0, 'roller'); Part.circle(s, 0, 0, 15.0); Part.circle(s, 0, 0, 2.5)
    for i in range(6): Part.circle(s, 9.3 * math.cos(i * TAU / 6), 9.3 * math.sin(i * TAU / 6), 3.4)
    r.extrude(s, ROLLER_W, 'new', 'largest')
    for z0, d in ((0.0, 3.05), (ROLLER_W, -3.05)):
        s = r.sketch(z0, 'bearing pocket'); Part.circle(s, 0, 0, 3.525); r.extrude(s, d, 'cut', 'all')
    r.finish('Front roller')
    G.root().occurrences.addExistingComponent(r.comp, T_profile(W - 0.5 - ROLLER_W, WB, ROLLER_Z))
    b = Part('B02 Bearing 683ZZ 3x7x3', T_profile(0.5, WB, ROLLER_Z)); s = b.sketch(0, 'ring'); Part.circle(s, 0, 0, 3.5); Part.circle(s, 0, 0, 1.5); b.extrude(s, 3.0, 'new', 'ring'); b.finish('683ZZ')
    for yc_ in (0.5 + ROLLER_W - 3.0, W - 0.5 - ROLLER_W, W - 0.5 - 3.0): G.root().occurrences.addExistingComponent(b.comp, T_profile(yc_, WB, ROLLER_Z))
    a = Part('H05 Roller screw M3x16', T_profile(-3.0, WB, ROLLER_Z))
    s = a.sketch(0, 'shank'); Part.circle(s, 0, 0, 1.5); a.extrude(s, 16.0, 'new', 'all')
    s = a.sketch(0, 'head'); Part.circle(s, 0, 0, 2.75); a.extrude(s, -2.0, 'join', 'all'); a.finish('M3x16')
    G.root().occurrences.addExistingComponent(a.comp, T_profile_flipped(W + 3.0, WB, ROLLER_Z))

def build_motor_screws():
    # button-head M3x25 from the motor's free face (1.15 mm from the 47T gear), nut on the far side of the middle plate
    y_head = Y['MOTOR'][0] - 1.65
    ms = Part('H06 Motor screw M3x25 + nut', T_profile(y_head, MOTOR_SCREW[0], MOTOR_SCREW[1]))
    s = ms.sketch(0, 'head'); Part.circle(s, 0, 0, 2.85); ms.extrude(s, 1.65, 'new', 'all')
    s = ms.sketch(1.65, 'shank'); Part.circle(s, 0, 0, 1.45); ms.extrude(s, 25.0, 'join', 'all')
    s = ms.sketch(Y['MID'][1] - y_head, 'nut'); Part.hexagon(s, 5.5); ms.extrude(s, 2.4, 'join', 'all')
    ms.finish('M3x25 + nut')
    G.root().occurrences.addExistingComponent(ms.comp, T_profile(y_head, MOTOR_SCREW[0], -MOTOR_SCREW[1]))

STRUCTURE = dict(payload_ref=build_reference_payload, plates=build_side_plates, middle=build_middle_plate, floor=build_floor, edeck=build_edeck, topdeck=build_topdeck, tray=build_tray_pad_hood,
                 bridge=build_bridge, nose=build_nose, rollers=build_rollers, motor_screws=build_motor_screws)

def stage_structure(only=None):
    done = []
    for k, fn in STRUCTURE.items():
        if only and k not in only: continue
        fn(); done.append(k)
    return {'built': done}

def stage_names():
    """Strip the ' (n)' suffixes Fusion adds when a same-named component is replaced."""
    d = G.des(); names = set(c.name for c in d.allComponents); fixed = []
    for c in d.allComponents:
        m = re.match(r'^(.*\S) \(\d+\)$', c.name)
        if m and not c.name.startswith(('DC_', 'wheel', 'SG90', 'battery', 'controller', 'Sensor', 'L298N', 'IR_')) and m.group(1) not in names:
            c.name = m.group(1); names.add(m.group(1)); fixed.append(c.name)
    return {'renamed': fixed}

# =====================================================================================
# kit parts (external references from ME371 / Kit Components)
# =====================================================================================
SERVO_TAB_TOP = 27.95
KIT = {
    'DC_gearbox_assembly':       [((39.7, yf(35.3), 0.0), (-1, 0, 0), (0, -1, 0), (0, 0, 1))],
    'wheel_tire_asm':            [((-16.4593, yf(-5.4) + 39.98, -19.9588), (1, 0, 0), (0, 0, 1), (0, -1, 0)),
                                  ((-16.4593, yf(W + 5.4) - 39.98, 19.9588), (1, 0, 0), (0, 0, -1), (0, 1, 0))],
    'SG90':                      [((-14.0 + 1.5, -27.8, SERVO_TAB_TOP - 24.47), (-1, 0, 0), (0, 0, 1), (0, 1, 0))],
    'battery_box':               [((116.2, 0.0, Z_FLOOR1 + 21.98), (1, 0, 0), (0, 0, 1), (0, -1, 0))],
    'controller_board_complete': [((113.35 + 29.76, 22.9, 16.5 - 10.82), (0, -1, 0), (0, 0, 1), (-1, 0, 0))],
    'Sensor_Shield_v5_0':        [((113.35, -1.1, 28.9 + 8.0), (1, 0, 0), (0, 1, 0), (0, 0, 1))],
    'L298N Driver':              [((62.25, yf(55.25), 13.5 + 4.5), (1, 0, 0), (0, 0, 1), (0, -1, 0))],
    'IR_receiver':               [((-46.0, 0.0, 43.0), (0, 1, 0), (-1, 0, 0), (0, 0, 1))],
}

def stage_kit(only=None):
    app = G.app(); proj = [p for p in app.data.dataProjects if p.name == 'ME371'][0]
    folder = [f for f in proj.rootFolder.dataFolders if f.name == 'Kit Components'][0]
    files = {d.name: d for d in folder.dataFiles}
    rt = G.root(); placed = {}
    for name, poses in KIT.items():
        if only and name not in only: continue
        for o in [o for o in rt.occurrences if o.component.name.startswith(name)]: o.deleteMe()
        G.delete_occ('H05 Roller axle M3x20 + locknut')
        for (org, xa, ya, za) in poses:
            occ = rt.occurrences.addByInsert(files[name], matrix(org, xa, ya, za), True)
            bb = occ.boundingBox
            placed.setdefault(name, []).append([[round(bb.minPoint.x * 10, 1), round(bb.minPoint.y * 10, 1), round(bb.minPoint.z * 10, 1)],
                                                [round(bb.maxPoint.x * 10, 1), round(bb.maxPoint.y * 10, 1), round(bb.maxPoint.z * 10, 1)]])
    return placed

# =====================================================================================
# assembly relationships: rigid groups, as-built joints, motion links (gear ratios)
# =====================================================================================
def _occs(prefix): return [o for o in G.root().occurrences if o.component.name.startswith(prefix)]

def _cyl_face(occ, r_mm, axis=None, tol=0.03):
    """First cylindrical face (assembly-context proxy) of the given radius whose axis is parallel to 'axis'."""
    for b in occ.bRepBodies:
        for f in b.faces:
            g = f.geometry
            if g.surfaceType == adsk.core.SurfaceTypes.CylinderSurfaceType and abs(g.radius * 10.0 - r_mm) < tol:
                if axis is None or abs(abs(g.axis.x * axis[0] + g.axis.y * axis[1] + g.axis.z * axis[2]) - 1.0) < 1e-4: return f
    raise RuntimeError('no cylinder r=%s on %s' % (r_mm, occ.name))

def _tf(o):
    try: return o.transform2
    except Exception: return o.transform

def _pose(o):
    """(angle of the local x axis about the lateral axis, angle about the vertical axis, lateral position in mm)"""
    (org, xa, ya, za) = _tf(o).getAsCoordinateSystem()
    return math.atan2(xa.z, xa.x), math.atan2(xa.y, xa.x), org.y * 10.0

def _wrap(a): return (a + math.pi) % TAU - math.pi

LOCK_NAMES = {'1': 'G17 LOCK 1st (G1-axle)', '2': 'G17 LOCK 2nd (G2-axle)', '3': 'G17 LOCK 3rd (G3-axle)', 'R': 'G17 LOCK reverse (GR-axle)'}
GEAR_JOINT = {'1': 'G17 G1 on axle', '2': 'G17 G2 on axle', '3': 'G17 G3 on axle', 'R': 'G17 GR on axle'}

def current_gear():
    jc = G.root().asBuiltJoints.itemByName('G17 Shift cam (servo)')
    th = TH['2'] + math.degrees(jc.jointMotion.rotationValue)
    return min(ORDER, key=lambda k: abs(TH[k] - th)), th

def shift_to(gear, step_deg=2.0, animate=True):
    """Move the whole shift mechanism to 'gear' (R/1/2/3) the way the car does it: release the engaged gear, sweep the cam detent by detent
    with both forks and sleeves following the cam law, then lock the new gear to the axle. As-built pose = 2nd gear (cam joint value 0).
    Fusion motion links are absolute, so the axle is first turned to the target gear's joint value; then enabling the 1:1 link causes no jump."""
    gear = str(gear).upper(); rt = G.root(); des = G.des()
    if gear not in TH: raise ValueError('gear must be R, 1, 2 or 3')
    J = lambda n: rt.asBuiltJoints.itemByName(n).jointMotion
    jc, jA, jB, jax = J('G17 Shift cam (servo)'), J('G17 Fork A on rail'), J('G17 Fork B on rail'), J('G17 Rear axle')
    locks = {k: rt.motionLinks.itemByName(n) for k, n in LOCK_NAMES.items()}
    contact = des.isContactAnalysisEnabled
    if contact: des.isContactAnalysisEnabled = False
    cur, th = current_gear(); path = ORDER[ORDER.index(cur):ORDER.index(gear) + 1] if ORDER.index(gear) >= ORDER.index(cur) else ORDER[ORDER.index(gear):ORDER.index(cur) + 1][::-1]
    vp = G.app().activeViewport; log = []
    for g in path[1:] if path[0] == cur and abs(th - TH[cur]) < 0.5 else path:
        for l in locks.values(): l.isSuppressed = True
        jax.rotationValue = J(GEAR_JOINT[g]).rotationValue                 # dogs of the arriving sleeve now face the pockets of gear g
        n = max(1, int(math.ceil(abs(TH[g] - th) / step_deg)))
        for i in range(1, n + 1):
            t = th + (TH[g] - th) * i / n
            jc.rotationValue = math.radians(t - TH['2']); jA.slideValue = -disp('A', t) * G.MM; jB.slideValue = (disp('B', t) + 4.0) * G.MM
            if animate: adsk.doEvents(); vp.refresh()
        th = TH[g]; locks[g].isSuppressed = False
        log.append({'gear': g, 'cam_deg': round(TH['2'] + math.degrees(jc.rotationValue), 1), 'sleeveA_mm': round(-jA.slideValue * 10, 2), 'sleeveB_mm': round(jB.slideValue * 10 - 4.0, 2)})
    if not log:
        for k, l in locks.items(): l.isSuppressed = (k != gear)
    if contact: des.isContactAnalysisEnabled = True
    return {'from': cur, 'to': gear, 'steps': log, 'locked': [k for k, l in locks.items() if not l.isSuppressed]}

def clear_joints():
    """Remove the G17 motion links, as-built joints and rigid groups (run before rebuilding a part they reference)."""
    rt = G.root(); n = 0
    for coll in (rt.motionLinks, rt.asBuiltJoints, rt.rigidGroups):
        for it in [coll.item(i) for i in range(coll.count)]:
            if it.name.startswith('G17'): it.deleteMe(); n += 1
    return {'removed': n}

def stage_joints():
    rt = G.root(); out = {'groups': [], 'joints': [], 'links': [], 'notes': []}
    for coll in (rt.motionLinks, rt.asBuiltJoints, rt.rigidGroups):
        for it in [coll.item(i) for i in range(coll.count)]:
            if it.name.startswith('G17'): it.deleteMe()
    one = lambda p: _occs(p)[0]
    def group(name, occs):
        oc = adsk.core.ObjectCollection.create()
        for o in occs: oc.add(o)
        g = rt.rigidGroups.add(oc, True); g.name = name; out['groups'].append('%s (%d)' % (name, oc.count)); return g
    static = []
    for p in ('P15', 'P16', 'P17', 'P18', 'P19', 'P20', 'P21', 'P22', 'P23', 'P26', 'DC_', 'SG90', 'battery', 'controller', 'Sensor', 'L298N', 'IR_', 'H01', 'H03', 'H05', 'H06', 'B01', 'B02', 'REF'):
        static += _occs(p)
    group('G17 Chassis (fixed)', static)
    one('P16').isGroundToParent = True
    group('G17 Rear axle + wheels', _occs('M01') + _occs('wheel') + _occs('P09') + _occs('P10') + _occs('P11'))
    group('G17 Input shaft', _occs('P01') + _occs('P02') + _occs('H02'))
    pins = sorted(_occs('H04'), key=lambda o: -_tf(o).translation.y)          # +Y = car left = fork A side
    base = one('P16'); LAT, VERT = (0, 1, 0), (0, 0, 1)
    KP = adsk.fusion.JointKeyPointTypes.MiddleKeyPoint; ZD = adsk.fusion.JointDirections.ZAxisJointDirection
    def joint(name, occ, other, face, kind):
        geo = adsk.fusion.JointGeometry.createByNonPlanarFace(face, KP)
        inp = rt.asBuiltJoints.createInput(occ, other, geo)
        if kind == 'rev': inp.setAsRevoluteJointMotion(ZD)
        else: inp.setAsSliderJointMotion(ZD)
        j = rt.asBuiltJoints.add(inp); j.name = name; out['joints'].append(name); return j
    J = {}
    J['axle'] = joint('G17 Rear axle', one('M01'), base, _cyl_face(one('M01'), 3.0, LAT), 'rev')
    J['input'] = joint('G17 Input shaft (motor)', one('P01'), base, _cyl_face(one('P01'), 1.5, LAT), 'rev')          # Rev F pin bore 3.0
    for k, pre in (('G1', 'P03'), ('G2', 'P04'), ('G3', 'P05'), ('GR', 'P06')):
        J[k] = joint('G17 %s on axle' % k, one(pre), base, _cyl_face(one(pre), 3.9, LAT), 'rev')        # Rev F bore 7.8
    J['idler'] = joint('G17 Reverse idler', one('P07'), base, _cyl_face(one('P07'), 1.7, LAT), 'rev')          # Rev F bore 3.4
    J['cam'] = joint('G17 Shift cam (servo)', one('P12'), base, _cyl_face(one('P12'), 3.8, VERT), 'rev')
    for i, o in enumerate(_occs('P24')): joint('G17 Front roller %d' % (i + 1), o, base, _cyl_face(o, 15.0, LAT), 'rev')
    J['forkA'] = joint('G17 Fork A on rail', one('P13'), base, _cyl_face(one('P13'), 1.7, LAT), 'slide')      # Rev F rail bore 3.4
    J['forkB'] = joint('G17 Fork B on rail', one('P14'), base, _cyl_face(one('P14'), 1.7, LAT), 'slide')
    # Fusion's contact solver pushes a follower only if nothing is rigidly attached to it, so the pins slide on their own joints
    # (direction taken from the rail socket in the side plate) and the forks follow them through 1:1 motion links
    rail_socket = _cyl_face(base, 1.55, LAT)
    J['pinA'] = joint('G17 Follower pin A slide', pins[0], base, rail_socket, 'slide')
    J['pinB'] = joint('G17 Follower pin B slide', pins[1], base, rail_socket, 'slide')
    sl = sorted(_occs('P08'), key=lambda o: -_tf(o).translation.y)            # sleeve A (left) first
    J['slA'] = joint('G17 Sleeve A in fork A', sl[0], one('P13'), _cyl_face(sl[0], 11.0, LAT), 'rev')
    J['slB'] = joint('G17 Sleeve B in fork B', sl[1], one('P14'), _cyl_face(sl[1], 11.0, LAT), 'rev')
    # ---- motion links: constant-mesh ratios; the axle is locked to the engaged gear (2nd, as built) ----
    # Fusion cannot drive a joint through the API while another occurrence in its link chain is grounded, so make sure only the side plate is.
    for o in rt.occurrences:
        if o.isGroundToParent and not o.component.name.startswith('P16'): o.isGroundToParent = False
    G.des().isContactAnalysisEnabled = False
    watch = {'input': one('P01'), 'G1': one('P03'), 'G2': one('P04'), 'G3': one('P05'), 'GR': one('P06'), 'idler': one('P07'), 'axle': one('M01'), 'slA': sl[0], 'slB': sl[1]}
    sign = {}                                   # world direction of each joint's positive value, measured before any link exists
    for k, o in watch.items():
        m = J[k].jointMotion; p0 = _pose(o)[0]; m.rotationValue = 0.2; d = _wrap(_pose(o)[0] - p0); m.rotationValue = 0.0
        sign[k] = 1 if d > 0 else -1
    out['joint_sign'] = sign
    ssign = {}
    for k, o in (('pinA', pins[0]), ('pinB', pins[1]), ('forkA', one('P13')), ('forkB', one('P14'))):
        m = J[k].jointMotion; y0 = _pose(o)[2]; m.slideValue = 0.1; ssign[k] = 1 if _pose(o)[2] - y0 > 0 else -1; m.slideValue = 0.0
    for tag in 'AB':
        li = rt.motionLinks.createInput(J['pin' + tag], J['fork' + tag])
        li.valueOne = adsk.core.ValueInput.createByString('10 mm'); li.valueTwo = adsk.core.ValueInput.createByString('10 mm')
        li.isReversed = (ssign['pin' + tag] * ssign['fork' + tag]) < 0
        ml = rt.motionLinks.add(li); ml.name = 'G17 fork %s follows pin' % tag; out['links'].append(ml.name)
    LINKS = [('input', 'G1', 13, 52, -1, 'G17 input-G1 13:52', False), ('input', 'G2', 29, 36, -1, 'G17 input-G2 29:36', False), ('input', 'G3', 47, 18, -1, 'G17 input-G3 47:18', False),
             ('input', 'idler', 17, 17, -1, 'G17 input-idler 17:17', False), ('idler', 'GR', 17, 41, -1, 'G17 idler-GR 17:41', False),
             ('G2', 'axle', 1, 1, +1, LOCK_NAMES['2'], False), ('G1', 'axle', 1, 1, +1, LOCK_NAMES['1'], True),
             ('G3', 'axle', 1, 1, +1, LOCK_NAMES['3'], True), ('GR', 'axle', 1, 1, +1, LOCK_NAMES['R'], True),
             ('axle', 'slA', 1, 1, +1, 'G17 axle-slA 1:1', False), ('axle', 'slB', 1, 1, +1, 'G17 axle-slB 1:1', False)]
    for (a, b, za, zb, sgn, name, suppressed) in LINKS:
        li = rt.motionLinks.createInput(J[a], J[b])
        li.valueOne = adsk.core.ValueInput.createByString('360 deg'); li.valueTwo = adsk.core.ValueInput.createByString('%.6f deg' % (360.0 * za / zb,))
        li.isReversed = (sgn * sign[a] * sign[b]) < 0          # not reversed = both joint values grow together
        ml = rt.motionLinks.add(li); ml.name = name; ml.isSuppressed = suppressed; out['links'].append(name)
    # ---- check: drive the motor joint and compare every member with its tooth ratio ----
    p0 = {k: _pose(o)[0] for k, o in watch.items()}
    J['input'].jointMotion.rotationValue = math.radians(36.0)
    d = {k: math.degrees(_wrap(_pose(o)[0] - p0[k])) for k, o in watch.items()}
    J['input'].jointMotion.rotationValue = 0.0
    exp = {'G1': -13 / 52.0, 'G2': -29 / 36.0, 'G3': -47 / 18.0, 'idler': -1.0, 'GR': 17 / 41.0, 'axle': -29 / 36.0, 'slA': -29 / 36.0, 'slB': -29 / 36.0}
    out['drive_test_deg'] = {k: round(v, 3) for k, v in d.items()}
    out['drive_test_ok'] = all(abs(_wrap(math.radians(d[k] - d['input'] * r))) < 1e-3 for k, r in exp.items())
    out['limits'] = stage_joint_limits()
    # contact set: the cam-slot walls push the two follower pins (contact analysis restricted to this set, so it stays cheap)
    d = G.des()
    for i in range(d.contactSets.count - 1, -1, -1): d.contactSets.item(i).deleteMe()
    cs = d.contactSets.add([one('P12'), pins[0], pins[1]]); cs.name = 'G17 cam slots + follower pins'
    d.isContactAnalysisEnabled = True; d.isContactSetAnalysis = True
    out['contact_sets'] = [d.contactSets.item(i).name for i in range(d.contactSets.count)]
    return out

def stage_joint_limits():
    """Travel limits for the forks and the cam, measured from the as-built position (2nd gear)."""
    rt = G.root(); out = {}
    def probe(j, occ, idx, val):
        m = j.jointMotion
        p0 = _pose(occ)[idx]
        if idx == 2: m.slideValue = val
        else: m.rotationValue = val
        p1 = _pose(occ)[idx]
        if idx == 2: m.slideValue = 0.0
        else: m.rotationValue = 0.0
        return (p1 - p0) if idx == 2 else _wrap(p1 - p0)
    one = lambda p: _occs(p)[0]
    # fork A: +-4 mm about neutral; fork B sits 4 mm toward the car's left (+Y) and may travel 8 mm to the right
    for name, pre, lo_y, hi_y in (('G17 Fork A on rail', 'P13', -4.2, 4.2), ('G17 Fork B on rail', 'P14', -8.2, 0.2)):
        j = rt.asBuiltJoints.itemByName(name); dy = probe(j, one(pre), 2, 0.1)      # mm moved along +Y for +1 mm of joint value
        s = 1.0 if dy > 0 else -1.0
        lo, hi = sorted((s * lo_y, s * hi_y)); lim = j.jointMotion.slideLimits
        lim.isMinimumValueEnabled = True; lim.minimumValue = lo * 0.1; lim.isMaximumValueEnabled = True; lim.maximumValue = hi * 0.1
        out[name] = {'dy_per_mm': round(dy, 4), 'limits_mm': [lo, hi]}
    j = rt.asBuiltJoints.itemByName('G17 Shift cam (servo)'); da = probe(j, one('P12'), 1, math.radians(5.0))
    s = 1.0 if da > 0 else -1.0                                                     # cam angle (deg, as in TH) grows with rotation about +Z
    lo, hi = sorted((s * math.radians(TH['R'] - TH['2']), s * math.radians(TH['3'] - TH['2']))); lim = j.jointMotion.rotationLimits
    lim.isMinimumValueEnabled = True; lim.minimumValue = lo; lim.isMaximumValueEnabled = True; lim.maximumValue = hi
    out['cam'] = {'dyaw_deg_per_5deg': round(math.degrees(da), 3), 'limits_deg': [round(math.degrees(lo), 1), round(math.degrees(hi), 1)]}
    return out

# =====================================================================================
# one Fusion document per part: export the internal components, then re-link the assembly to the files
# =====================================================================================
# Rev E9.1 (2026-09-28): the G17 Car folder was deleted; the working copy of the project is ME371 / Final Project
ASM_FOLDER = ('Final Project',)
ASM_NAME = 'Racer Assembly'
PARTS_PATH = ('Final Project', 'Parts')
KIT_PATH = ('Final Project', 'Kit Components')

PROJECT = 'ME371_GroupProject'        # the team master since 2026-09-28 (ME371 / Final Project is Diyun's personal copy)

def _data_folder(path=PARTS_PATH, create=True):
    proj = [p for p in G.app().data.dataProjects if p.name == PROJECT][0]
    f = proj.rootFolder
    for name in path:
        nxt = None
        for sub in f.dataFolders:
            if sub.name == name: nxt = sub; break
        if nxt is None:
            if not create: return None
            nxt = f.dataFolders.add(name)
        f = nxt
    return f

def internal_components():
    """Unique internal (not externally referenced) components that have occurrences in the root, in browser order."""
    seen, out = set(), []
    for o in G.root().occurrences:
        if o.isReferencedComponent or o.component.name in seen: continue
        seen.add(o.component.name); out.append(o.component)
    return out

def export_parts(names, wait_s=45.0):
    """Save Copy As for each named internal component into ME371 / G17 Car / Parts. Skips names that already exist there."""
    import time
    folder = _data_folder(); have = set(d.name for d in folder.dataFiles)
    comps = {c.name: c for c in internal_components()}
    futures, out = {}, {}
    for n in names:
        if n in have: out[n] = 'exists'; continue
        if n not in comps: out[n] = 'not an internal component'; continue
        futures[n] = comps[n].saveCopyAs(n, folder, 'Group 17 car, exported from G17 Racer Assembly rev E3', '')
    t0 = time.time()
    while time.time() - t0 < wait_s:
        adsk.doEvents()
        if all(f.uploadState != adsk.core.UploadStates.UploadProcessing for f in futures.values()): break
        time.sleep(0.4)
    for n, f in futures.items():
        st = f.uploadState
        out[n] = 'finished' if st == adsk.core.UploadStates.UploadFinished else ('FAILED' if st == adsk.core.UploadStates.UploadFailed else 'still uploading')
    return out

def _mat_mul(A, B): return [sum(A[4 * i + k] * B[4 * k + j] for k in range(4)) for i in range(4) for j in range(4)]

def _rigid_inv(A):
    R = [[A[0], A[1], A[2]], [A[4], A[5], A[6]], [A[8], A[9], A[10]]]; t = [A[3], A[7], A[11]]
    Rt = [[R[j][i] for j in range(3)] for i in range(3)]; ti = [-sum(Rt[i][k] * t[k] for k in range(3)) for i in range(3)]
    return [Rt[0][0], Rt[0][1], Rt[0][2], ti[0], Rt[1][0], Rt[1][1], Rt[1][2], ti[1], Rt[2][0], Rt[2][1], Rt[2][2], ti[2], 0, 0, 0, 1]

def repair_copies():
    """Copies made with addExistingComponent on a referenced component came out as T_copy x T_first. Recover T_copy and re-insert them properly."""
    rt = G.root(); folder = _data_folder(create=False); files = {d.name: d for d in folder.dataFiles}; out = {}
    groups = {}
    for o in rt.occurrences: groups.setdefault(o.component.name, []).append(o)
    for n, occs in groups.items():
        if len(occs) < 2 or n not in files: continue
        T1 = list(_tf(occs[0]).asArray()); inv = _rigid_inv(T1); fixed = []
        for o in occs[1:]:
            T2 = _mat_mul(list(_tf(o).asArray()), inv)
            m = adsk.core.Matrix3D.create(); m.setWithArray(T2); fixed.append((m, o.isLightBulbOn))
        for o in reversed(occs[1:]): o.deleteMe()
        for (m, vis) in fixed:
            oc = rt.occurrences.addByInsert(files[n], m, True); oc.isLightBulbOn = vis
        out[n] = len(fixed)
    return out

def relink_parts(names):
    """Replace the internal component 'name' by a reference to its file in the Parts folder, keeping every occurrence's transform."""
    rt = G.root(); folder = _data_folder(create=False); files = {d.name: d for d in folder.dataFiles}
    out = {}
    for n in names:
        occs = [o for o in rt.occurrences if o.component.name == n]
        if not occs: out[n] = 'no occurrence'; continue
        if occs[0].isReferencedComponent: out[n] = 'already linked'; continue
        if n not in files: out[n] = 'file missing'; continue
        poses = [(_tf(o).copy(), o.isLightBulbOn) for o in occs]
        for o in reversed(occs): o.deleteMe()
        # one addByInsert per occurrence: addExistingComponent on a referenced component composes the new transform with the first one
        for (m, vis) in poses:
            oc = rt.occurrences.addByInsert(files[n], m, True); oc.isLightBulbOn = vis
        out[n] = 'linked x%d as %s' % (len(poses), oc.component.name)
    return out

def fix_part_file_appearance(name, key):
    """Open one part document, paint all its bodies with the G17 appearance 'key', save and close it (the assembly stays open)."""
    app = G.app(); asm = app.activeDocument
    f = [d for d in _data_folder(create=False).dataFiles if d.name == name][0]
    doc = app.documents.open(f, True)
    try:
        ap = _appearance(key)                      # created in the now-active part design
        d = adsk.fusion.Design.cast(doc.products.itemByProductType('DesignProductType'))
        n = 0
        for b in d.rootComponent.bRepBodies: b.appearance = ap; n += 1
        doc.save('appearance restored (%s)' % key)
    finally:
        doc.close(False); asm.activate()
    return n

def update_references():
    """Pull the latest version of every out-of-date referenced document into the active assembly."""
    doc = G.app().activeDocument; n = 0
    for r in doc.documentReferences:
        if r.isOutOfDate: r.getLatestVersion(); n += 1
    return n

# =====================================================================================
# root fillets on the gears (rev E5) - applied inside each gear's own part document
# =====================================================================================
ROOT_FILLET = 0.3
GEAR_RINGS = {   # part-number prefix -> gear rings in the part's own coordinates: (teeth, profile shift, z0, z1, appearance key of the band or None)
    'P01': [(13, 0.3, 2.1, 7.1, 'g1'), (47, 0.0, 26.6, 31.6, 'g3')],
    'P02': [(29, 0.0, 2.2, 7.2, 'g2'), (17, 0.0, 23.4, 28.4, 'gr')],
    'P03': [(52, -0.3, 0.0, 6.0, None)], 'P04': [(36, 0.0, 0.0, 6.0, None)], 'P05': [(18, 0.0, 0.0, 6.0, None)],
    'P06': [(41, 0.0, 0.0, 6.0, None)], 'P07': [(17, 0.0, 0.0, 5.0, None)],
}

def _root_edges(body, z, x, z0, z1, m=1.0):
    r = m * z / 2.0; rb = r * math.cos(math.radians(20.0)); rf = r - m * (1.25 - x)
    if not rf < rb - 0.1 * m: rf = max(rf, rb * 1.0005)          # same rule as g17lib.gear_outline: where the flanks meet the root arc
    oc = adsk.core.ObjectCollection.create()
    for e in body.edges:
        if e.geometry.curveType != adsk.core.Curve3DTypes.Line3DCurveType: continue
        a, b = e.startVertex.geometry, e.endVertex.geometry
        za, zb = sorted((a.z * 10.0, b.z * 10.0))
        if abs(za - z0) > 1e-3 or abs(zb - z1) > 1e-3: continue
        if abs(math.hypot(a.x, a.y) * 10.0 - rf) < 2e-3 and abs(math.hypot(b.x, b.y) * 10.0 - rf) < 2e-3: oc.add(e)
    return oc

def add_root_fillets(prefix, radius=ROOT_FILLET, shot=None):
    """Open the gear's part document, fillet every tooth root, keep the band colours, save and close. Returns a small report."""
    app = G.app(); prev = app.activeDocument
    f = [d for d in _data_folder(create=False).dataFiles if d.name.startswith(prefix + ' ')][0]
    doc = app.documents.open(f, True); rep = {'file': f.name, 'rings': []}
    try:
        d = adsk.fusion.Design.cast(doc.products.itemByProductType('DesignProductType')); comp = d.rootComponent
        body = comp.bRepBodies.item(0); rep['vol_before'] = round(body.volume, 4)
        if any(ft.name.startswith('root fillet') for ft in comp.features.filletFeatures):
            rep['skipped'] = 'already filleted'; return rep
        for (z, x, z0, z1, key) in GEAR_RINGS[prefix]:
            edges = _root_edges(body, z, x, z0, z1)
            if edges.count != 2 * z: raise RuntimeError('%s %dT: found %d root edges, expected %d' % (prefix, z, edges.count, 2 * z))
            fi = comp.features.filletFeatures.createInput()
            fi.addConstantRadiusEdgeSet(edges, adsk.core.ValueInput.createByReal(radius * G.MM), False)
            ft = comp.features.filletFeatures.add(fi); ft.name = 'root fillet %dT r%.2f' % (z, radius)
            body = comp.bRepBodies.item(0)
            if key:
                ap = d.appearances.itemByName('G17 ' + key)
                if ap:
                    for face in ft.faces: face.appearance = ap
            rep['rings'].append('%dT: %d edges' % (z, edges.count))
        rep['vol_after'] = round(comp.bRepBodies.item(0).volume, 4)
        if shot:
            vp = app.activeViewport; cam = vp.camera; cam.isFitView = True; cam.isSmoothTransition = False; vp.camera = cam; vp.fit(); vp.refresh(); adsk.doEvents()
            vp.saveAsImageFile(shot, 2000, 1300)
        doc.save('root fillets r%.2f on every tooth root (rev E5)' % radius)
    finally:
        doc.close(False)
        try: prev.activate()
        except Exception: pass
    return rep

def rebuild_gear_part_file(prefix, nn, key, radius=ROOT_FILLET, **kw):
    """Wipe and regenerate a driven gear inside its own part document (same local frame, so the assembly placement is unchanged)."""
    app = G.app(); prev = app.activeDocument
    f = [d for d in _data_folder(create=False).dataFiles if d.name.startswith(prefix + ' ')][0]
    doc = app.documents.open(f, True); rep = {'file': f.name}
    try:
        d = adsk.fusion.Design.cast(doc.products.itemByProductType('DesignProductType')); comp = d.rootComponent
        rep['vol_before'] = round(comp.bRepBodies.item(0).volume, 4)
        tl = d.timeline
        for i in range(tl.count - 1, -1, -1):
            e = tl.item(i).entity
            if e is not None: e.deleteMe()
        p = Part.wrap(comp); _driven_gear_body(p, nn, **kw)
        body = comp.bRepBodies.item(0); body.name = f.name
        z, x = nn, kw.get('x', 0.0)
        edges = _root_edges(body, z, x, 0.0, 6.0)
        if edges.count != 2 * z: raise RuntimeError('%s: %d root edges, expected %d' % (prefix, edges.count, 2 * z))
        fi = comp.features.filletFeatures.createInput()
        fi.addConstantRadiusEdgeSet(edges, adsk.core.ValueInput.createByReal(radius * G.MM), False)
        ft = comp.features.filletFeatures.add(fi); ft.name = 'root fillet %dT r%.2f' % (z, radius)
        ap = _appearance(key)
        for b in comp.bRepBodies: b.appearance = ap
        rep['vol_after'] = round(comp.bRepBodies.item(0).volume, 4); rep['root_edges'] = edges.count
        rep['unhealthy'] = [tl.item(i).name for i in range(tl.count) if tl.item(i).healthState != adsk.fusion.FeatureHealthStates.HealthyFeatureHealthState]
        doc.save('regenerated with a clean root (no 3 um sliver faces) and root fillets r%.2f (rev E5)' % radius)
    finally:
        doc.close(False)
        try: prev.activate()
        except Exception: pass
    return rep

def chamfer_slot_tops(comp, size=0.4, z_top=4.0):
    """Chamfer the top edges of both cam slots. The follower pins end 0.2 mm below the top face (the servo horn sweeps over them), and
    with a plain slot the rim of the pin end rides on the slot wall: real parts do not care, but Fusion's contact solver stalls on that
    rim contact (rev E9, camrig.py). With the chamfer the pin touches the wall with its cylinder only. It is also the lead-in for the pins."""
    body = comp.bRepBodies.item(0); oc = adsk.core.ObjectCollection.create()
    for e in body.edges:
        ev = e.evaluator; ok, p0, p1 = ev.getParameterExtents(); ok, q = ev.getPointAtParameter((p0 + p1) / 2.0)
        if abs(q.z / G.MM - z_top) > 1e-4: continue
        r = math.hypot(q.x, q.y) / G.MM
        if CAM_R0 - 4.0 - CAM_HALF_W - 0.2 < r < CAM_R0 + 4.0 + CAM_HALF_W + 0.2: oc.add(e)
    ci = comp.features.chamferFeatures.createInput2()
    ci.chamferEdgeSets.addEqualDistanceChamferEdgeSet(oc, adsk.core.ValueInput.createByReal(size * G.MM), True)
    ft = comp.features.chamferFeatures.add(ci); ft.name = 'slot top chamfer %.1f' % size
    return oc.count

CAM_SEAT_R, CAM_RECESS = 12.0, 1.0          # rev E9: the horn sits on a raised seat r < 12; the slotted ring around it is 1 mm lower

def recess_slot_ring(comp, r_in=CAM_SEAT_R, depth=CAM_RECESS, z_top=4.0):
    """Lower the slotted ring of the cam by 'depth', leaving the horn seat (r < r_in) at full height. The follower pins end 0.2 mm below the
    horn; with a flat disc that put the rim of the pin END against the slot wall, which is what stalls Fusion's contact solver (camrig.py).
    With the ring recessed the pins stand 0.8 mm proud of the slot: the wall always bears on the cylindrical part of the pin."""
    if any(ft.name.startswith('slot ring recess') for ft in comp.features.extrudeFeatures): return 0
    p = Part.wrap(comp); p.body = comp.bRepBodies.item(0)
    s = p.sketch(z_top, 'ring outside the horn seat'); Part.circle(s, 0, 0, r_in); Part.circle(s, 0, 0, CAM_R + 0.5)
    p.extrude(s, -depth, 'cut', 'ring').name = 'slot ring recess'
    return 1

def rebuild_cam_slots(save=True, shot=None, slot_kw=None, chamfer=0.0, recess=False, note=''):
    """Rev E9: redraw the two slot sketches of P12 inside its own part document and re-point the two cut features at the new profiles.
    Every other feature - and with it the bore face that carries the assembly's cam joint - stays exactly as it is.
    Nothing is saved unless every timeline item is healthy afterwards."""
    app = G.app(); prev = app.activeDocument
    f = [d for d in _data_folder(create=False).dataFiles if d.name.startswith('P12 ')][0]
    doc = app.documents.open(f, True); rep = {'file': f.name, 'saved': False}
    try:
        d = adsk.fusion.Design.cast(doc.products.itemByProductType('DesignProductType')); comp = d.rootComponent; tl = d.timeline
        rep['timeline'] = [tl.item(i).name for i in range(tl.count)]
        rep['vol_before_mm3'] = round(comp.bRepBodies.item(0).volume * 1000, 1)
        for ft in [ft for ft in comp.features.chamferFeatures if ft.name.startswith('slot top chamfer')]: ft.deleteMe()
        for ft in [ft for ft in comp.features.offsetFacesFeatures if ft.name.startswith('Rev F FDM clearance: cam slots')]: ft.deleteMe()   # offset slot walls stall the contact solver
        for sl, phi in (('A', 180.0), ('B', 0.0)):
            sk = comp.sketches.itemByName('slot ' + sl); idx = sk.timelineObject.index
            old = adsk.fusion.ExtrudeFeature.cast(tl.item(idx + 1).entity)
            if old is None: raise RuntimeError('no extrude right after sketch slot ' + sl)
            old.deleteMe(); sk.deleteMe()                    # replace sketch + cut as a pair (an extrude cannot be re-pointed once its profile curves are gone)
            tl.markerPosition = idx                          # new features go in where the old pair was, before the bore / relief / pilot cuts
            sk = comp.sketches.add(comp.xYConstructionPlane); sk.name = 'slot ' + sl
            rho = []
            for c in _slot(sk, sl, phi, **(slot_kw or {})):
                if c.objectType != adsk.fusion.SketchFittedSpline.classType(): continue
                ev = c.geometry.evaluator; ok, p0, p1 = ev.getParameterExtents(); worst = 1e9; dev = 0.0; sg = 1.0 if sl == 'A' else -1.0
                for i in range(1601):
                    ok, dv, k = ev.getCurvature(p0 + (p1 - p0) * i / 1600.0)
                    if k > 1e-9: worst = min(worst, 1.0 / k / G.MM)
                    ok, q = ev.getPointAtParameter(p0 + (p1 - p0) * i / 1600.0); x, y = q.x / G.MM, q.y / G.MM
                    dv_ = math.hypot(x, y) - (CAM_R0 + disp(sl, math.degrees(math.atan2(sg * x, sg * y))))
                    if abs(dv_) > abs(dev): dev = dv_
                rho.append({'min_curvature_radius_mm': round(worst, 2), 'max_deviation_from_law_mm': round(dev, 4)})
            rep['slot %s centre line' % sl] = rho
            if sk.profiles.count != 1: raise RuntimeError('slot %s: %d profiles, expected 1' % (sl, sk.profiles.count))
            rep['slot %s area_mm2' % sl] = round(sk.profiles.item(0).areaProperties().area * 100, 2)
            p = Part.wrap(comp); p.body = comp.bRepBodies.item(0)
            p.extrude(sk, 4.0, 'cut', 'all').name = 'cut slot ' + sl
            tl.moveToEnd()
        if chamfer: rep['chamfered_edges'] = chamfer_slot_tops(comp, chamfer)
        if recess: rep['recess_added'] = recess_slot_ring(comp)
        else:
            for ft in [ft for ft in comp.features.extrudeFeatures if ft.name.startswith('slot ring recess')]: ft.deleteMe()
        body = comp.bRepBodies.item(0)
        rep['vol_after_mm3'] = round(body.volume * 1000, 1); rep['faces'] = body.faces.count
        caps = []
        for fc in body.faces:
            g = fc.geometry
            if g.surfaceType == adsk.core.SurfaceTypes.CylinderSurfaceType and abs(g.radius / G.MM - (slot_kw or {}).get('h', CAM_HALF_W)) < 0.02: caps.append((g.origin.x / G.MM, g.origin.y / G.MM))
        dmin = min(math.hypot(a[0] - b[0], a[1] - b[1]) for i, a in enumerate(caps) for b in caps[i + 1:])
        rep['caps'] = [(round(a, 3), round(b, 3)) for a, b in caps]; rep['thinnest_wall_between_slot_ends_mm'] = round(dmin - 2 * (slot_kw or {}).get('h', CAM_HALF_W), 3)
        rep['unhealthy'] = [tl.item(i).name for i in range(tl.count) if tl.item(i).healthState != adsk.fusion.FeatureHealthStates.HealthyFeatureHealthState]
        if shot:
            vp = app.activeViewport; cam = vp.camera; cam.viewOrientation = adsk.core.ViewOrientations.TopViewOrientation; cam.isFitView = True; cam.isSmoothTransition = False
            vp.camera = cam; vp.fit(); vp.refresh(); adsk.doEvents(); vp.saveAsImageFile(shot, 1600, 1600)
        if save and not rep['unhealthy'] and len(caps) == 4:
            doc.save('rev E9: new cam law (28 deg movements, blend 0.25), slot tails 5 deg (wall between the slot ends at the top 0.46 -> 2.95 mm), slots drawn as arcs + 5-point splines, outer wall by offset, inner wall one computed spline' + note)
            rep['saved'] = True
    finally:
        doc.close(False)
        try: prev.activate()
        except Exception: pass
    return rep

def open_assembly():
    app = G.app()
    for dd in app.documents:
        if dd.dataFile and dd.dataFile.name == ASM_NAME and dd.dataFile.parentFolder.name == ASM_FOLDER[-1]: dd.activate(); return dd.name
    f = [x for x in _data_folder(ASM_FOLDER, create=False).dataFiles if x.name == ASM_NAME][0]
    return app.documents.open(f, True).name

# =====================================================================================
# assembly built purely from the part documents (rev E6): no modelling history, only inserted files + relationships
# =====================================================================================
LAYOUT_JSON = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'assembly_layout.json')

def _layout_rows():
    rows = json.load(open(LAYOUT_JSON))['occurrences']
    def key(r):
        n = r['component']; kit = r['folder'] == 'Kit Components'
        grp = 5 if n.startswith('REF') else (4 if kit else {'P': 0, 'M': 1, 'B': 2, 'H': 3}.get(n[0], 4))
        return (grp, n, r['occurrence'])
    return sorted(rows, key=key)

def new_assembly_document(name, description):
    """Create an empty design and save it into ME371 / ASM_FOLDER (a document must be saved before files can be inserted into it)."""
    app = G.app(); folder = _data_folder(ASM_FOLDER, create=False)
    if any(d.name == name for d in folder.dataFiles): raise RuntimeError('a file called "%s" already exists in %s' % (name, '/'.join(ASM_FOLDER)))
    doc = app.documents.add(adsk.core.DocumentTypes.FusionDesignDocumentType)
    des = adsk.fusion.Design.cast(doc.products.itemByProductType('DesignProductType'))
    des.designType = adsk.fusion.DesignTypes.ParametricDesignType
    if not doc.saveAs(name, folder, description, ''): raise RuntimeError('saveAs failed')
    return doc.name

def _clean_matrix(A):
    """Matrix3D from a stored row-major 4x4 whose rotation part is re-orthonormalised (rounded numbers are rejected as 'invalid transform')."""
    def unit(v):
        n = math.sqrt(sum(c * c for c in v)); return [c / n for c in v]
    x = unit([A[0], A[4], A[8]]); y0 = [A[1], A[5], A[9]]
    d = sum(a * b for a, b in zip(x, y0)); y = unit([b - d * a for a, b in zip(x, y0)])
    z = [x[1] * y[2] - x[2] * y[1], x[2] * y[0] - x[0] * y[2], x[0] * y[1] - x[1] * y[0]]
    m = adsk.core.Matrix3D.create()
    m.setWithCoordinateSystem(adsk.core.Point3D.create(A[3], A[7], A[11]), adsk.core.Vector3D.create(*x), adsk.core.Vector3D.create(*y), adsk.core.Vector3D.create(*z))
    return m

def insert_from_layout(i0, i1):
    """Insert rows i0..i1-1 of the sorted layout into the active (saved) assembly document, each at its recorded transform."""
    rt = G.root(); rows = _layout_rows()[i0:i1]; files = {}
    for path in (PARTS_PATH, KIT_PATH):
        for d in _data_folder(path, create=False).dataFiles: files[(path[-1], d.name)] = d
    done = []
    for r in rows:
        occ = rt.occurrences.addByInsert(files[(r['folder'], r['file'])], _clean_matrix(r['transform']), True)
        occ.isLightBulbOn = r['visible']; done.append(occ.name)
    return {'inserted': done, 'total_rows': len(_layout_rows()), 'n_occ_now': rt.occurrences.count}

# =====================================================================================
# appearances
# =====================================================================================
COLORS = {'pla': (217, 211, 195), 'g1': (42, 120, 214), 'g2': (235, 104, 52), 'g3': (27, 175, 122), 'gr': (106, 88, 208), 'amber': (225, 150, 85), 'sand': (205, 181, 120),
          'steel': (150, 160, 172), 'tpu': (99, 194, 173), 'iron': (52, 52, 58), 'alu': (208, 212, 218)}

def _appearance(key):
    d = G.des(); name = 'G17 ' + key
    ap = d.appearances.itemByName(name)
    if ap: return ap
    base = None
    for lib in G.app().materialLibraries:
        if 'Appearance' not in lib.name: continue
        for cand in ('Plastic - Matte (White)', 'ABS (White)', 'Plastic - Glossy (White)'):
            base = lib.appearances.itemByName(cand)
            if base: break
        if base: break
    if base is None:
        lib = [l for l in G.app().materialLibraries if 'Appearance' in l.name][0]
        base = [a for a in lib.appearances if 'Plastic' in a.name][0]
    ap = d.appearances.addByCopy(base, name)
    r, g, b = COLORS[key]
    for pr in ap.appearanceProperties:
        cp = adsk.core.ColorProperty.cast(pr)
        if cp and cp.name in ('Color', 'Diffuse Color', 'color'):
            cp.value = adsk.core.Color.create(r, g, b, 255)
    return ap

def stage_appearance():
    rt = G.root(); done = {}
    def paint(prefixes, key):
        ap = _appearance(key)
        for o in rt.occurrences:
            if any(o.component.name.startswith(p) for p in prefixes):
                for b in o.component.bRepBodies: b.appearance = ap
                done[o.component.name] = key
    paint(['P15', 'P16', 'P17', 'P18', 'P19', 'P20', 'P21', 'P23', 'P24', 'P25', 'P26', 'P01', 'P02', 'P11'], 'pla')
    paint(['P03'], 'g1'); paint(['P04'], 'g2'); paint(['P05'], 'g3'); paint(['P06', 'P07'], 'gr')
    paint(['P08', 'P12'], 'amber'); paint(['P09', 'P10', 'P13', 'P14'], 'sand')
    paint(['B0', 'H0'], 'steel'); paint(['M01'], 'alu'); paint(['P22'], 'tpu')
    paint(['REF'], 'iron')
    # colour the gear bands on the two input clusters by face position along their axis
    for cname, bands in (('P01', ((2.1, 7.1, 'g1'), (26.6, 31.6, 'g3'))), ('P02', ((2.2, 7.2, 'g2'), (23.4, 28.4, 'gr')))):
        occ = [o for o in rt.occurrences if o.component.name.startswith(cname)][0]
        for body in occ.component.bRepBodies:
            for f in body.faces:
                bb = f.boundingBox; z0, z1 = bb.minPoint.z * 10, bb.maxPoint.z * 10
                for (a, b, key) in bands:
                    if z0 >= a - 0.02 and z1 <= b + 0.02 and (z1 - z0) > 0.5:
                        f.appearance = _appearance(key)
    return {'painted': len(done)}


# =====================================================================================
# Rev E9.1 (2026-09-28): repair unresolved references in place
# =====================================================================================
# Final Project / Racer Assembly was a copy of G17 Racer Assembly that still referenced the files in G17 Car / Parts (and the kit
# files in the project-root Kit Components). When G17 Car was deleted, all 47 part occurrences became unresolved references.
# What does NOT work on an unresolved occurrence: Occurrence.replace() and Occurrence.deleteMe() (both InternalValidationError
# findObjectPath); deleting the joints/links that point at it raises a recompute error and is rolled back.
# What works: Timeline.moveToBeginning() + deleteAllAfterMarker() (user parameters survive, they are not in the timeline), then
# insert_from_layout() for all 56 rows (now from Final Project / Parts and Final Project / Kit Components), then stage_joints().
#   repair_assembly_in_place()   # one call per step below if the MCP call would time out:
#   clear_timeline(); insert_from_layout(0, 14) ... (44, 56); stage_joints()

def _is_broken(o):
    try:
        o.component; return False
    except Exception:
        return True

def clear_timeline():
    """Delete every timeline item of the active design (occurrences, rigid groups, joints, motion links, snapshots)."""
    des = G.des(); tl = des.timeline; n = tl.count
    des.isContactAnalysisEnabled = False
    tl.moveToBeginning(); ok = tl.deleteAllAfterMarker(); tl.moveToEnd()
    return {'deleted': n, 'ok': ok, 'left': tl.count, 'user_parameters': des.userParameters.count}

def repair_assembly_in_place(batch=14):
    """Rebuild the active assembly from the layout: clear, re-insert all 56 occurrences, rebuild the relationships. Not saved."""
    out = {'clear': clear_timeline()}; n = len(_layout_rows())
    for i in range(0, n, batch): insert_from_layout(i, min(n, i + batch))
    G.des().computeAll(); r = stage_joints()
    out.update({'occurrences': G.root().occurrences.count, 'broken': sum(1 for o in G.root().occurrences if _is_broken(o)),
                'drive_test_ok': r['drive_test_ok'], 'home_deviation': home_deviation()})
    return out

def home_deviation():
    """Largest difference (cm / matrix entry) between every occurrence's transform and the recorded home pose; name-matched."""
    rows = {r['occurrence']: r['transform'] for r in json.load(open(LAYOUT_JSON))['occurrences']}; worst, missing = 0.0, []
    for o in G.root().occurrences:
        ref = rows.get(o.name)
        if ref is None: missing.append(o.name); continue
        worst = max(worst, max(abs(a - b) for a, b in zip(o.transform2.asArray(), ref)))
    return round(worst, 7), missing

def save_checked(description):
    """Save and report whether a new version really reached the server. Document.save() returns True but saves nothing while
    another user holds the design's edit lock (the Save button is greyed out) - check DataFile.inUseBy then."""
    doc = G.app().activeDocument; f = doc.dataFile; v0 = f.versionNumber
    doc.save(description)
    return {'returned_version': G.app().data.findFileById(f.id).versionNumber, 'was': v0, 'modified': doc.isModified,
            'in_use_by': [u.displayName for u in f.inUseBy]}

def relink_to_project(project_name, folders=(('Final Project', 'Parts'), ('Final Project', 'Kit Components')), limit=None):
    """Point every external reference of the ACTIVE assembly whose file lives outside `project_name` at the same-named file in
    `folders` of that project (Occurrence.replace, all occurrences of one design at once).
    Why this is needed: copying a folder or an assembly in the Data Panel keeps the copied assembly pointing at the ORIGINAL
    referenced files. The copy opens fine for its owner (who can reach the source project) and 'unresolved' for teammates who
    only have access to the project the copy was put in. replace() only works while the old reference still resolves."""
    app = G.app(); doc = app.activeDocument
    proj = [p for p in app.data.dataProjects if p.name == project_name][0]
    files = {}
    for path in folders:
        f = proj.rootFolder
        for n in path: f = [x for x in f.dataFolders if x.name == n][0]
        for d in f.dataFiles: files.setdefault(d.name, d)
    done, missing = [], set()
    while limit is None or len(done) < limit:
        todo = None
        for o in G.root().occurrences:
            if o.isReferencedComponent:
                src = o.documentReference.dataFile
                if src.parentProject.id != proj.id and src.name not in missing: todo = (o, src.name); break
        if todo is None: break
        o, name = todo; tgt = files.get(name)
        if tgt is None: missing.add(name); continue
        if not o.replace(tgt, True): raise RuntimeError('replace failed for ' + name)
        done.append(name)
    outside = sorted(set(r.dataFile.name for r in doc.documentReferences if r.dataFile.parentProject.id != proj.id))
    return {'relinked': done, 'missing': sorted(missing), 'outside_refs_left': outside}

"""Rev G styling study for the G17 side plates (plate coordinates: X = car X forward, Z = car Z up, mm).

Everything the plate must keep (bosses, screw holes, tab slots, USB/DC access) is listed as a constraint, the new outline and
windows are generated from a few rules (two window rows, one forward lean, one corner radius, one web width), every window is
checked against the constraints, and an SVG compares the old and new plates. The same numbers drive the Fusion edit.
"""
import math, json, os

LEAN = math.tan(math.radians(16.0))      # forward lean of every window's slanted sides (dx per dz)
R_WIN = 4.0                               # window corner radius
WEB = 5.5                                 # minimum web between two windows

# ---- old plate (Rev F), copied from g17build.side_plate -------------------------------------------------------------
OLD_OUTLINE = [(-46, 50), (143, 50), (143, -23.6), (132, -29.6), (111, -29.6), (103, -24.4), (20, -24.4), (12, -30.6), (-5, -30.6), (-22, -24.4), (-46, -17.0)]
OLD_WINDOWS = [(46, -14, 104, 6), (46, 19, 100, 42), (106, 19, 138, 42), (-36, 6, -26, 44), (108, -12, 128, 4), (2, 24, 40, 42), (-38, -14, -14, 2)]
USB_SLOT = (85.5, 13.5, 100, 17.0)       # left plate only, kept
C, IDLER, RAIL = 32.6, (24.78, 15.15), (-19.0, 29.5)
HOLES = dict(axle=((0, 0), 6.525), pin=((C, 0), 1.65), rail=(RAIL, 1.55), post_lo=((-42.5, 12), 1.6), post_hi=((-42.5, 34), 1.6),
             nose=((137, 5.5), 1.6), deck_lug=((103, 46), 1.6), hood_lug=((128, 46), 1.6), roller=((125, -18.6), 1.6))
BOSSES = dict(axle=((0, 0), 10.0), pin=((C, 0), 4.5), rail=(RAIL, 4.0))
FLOOR_SLOTS = [(62, -21.6, 78, -19.2), (84, -21.6, 100, -19.2)]
EDECK_SLOTS = [(48, 11.5, 64, 13.5), (118, 11.5, 134, 13.5)]
EDECK_SLOTS_G = [(48, 11.5, 64, 13.5), (96, 11.5, 108, 13.5)]     # Rev G: front tab moved back so the USB port window has room
USB_PORT = (115.75, 15.0, 132.75, 29.0)   # USB-B plug opening (port body X 116.8-131.7, Z 15.2-28.8, 1.25 mm inside the plate)
USB_WIN = None                              # set below: leaned parallelogram that contains USB_PORT
DC_PORT = ((94.0, 23.35), 5.6)            # barrel-plug opening (jack X 89.5-98.5, Z 18-28.7)

# ---- new outline: wedge nose + the same functional underside ---------------------------------------------------------
WEDGE_X0, WEDGE_Z1 = 112.0, 36.0          # top edge leaves Z 50 where the top deck ends (X 112) and meets the front edge at Z 36
NEW_OUTLINE = [(-46, 50), (WEDGE_X0, 50), (143, WEDGE_Z1), (143, -23.6), (132, -29.6), (111, -29.6), (103, -24.4), (20, -24.4), (12, -30.6), (-5, -30.6), (-22, -24.4), (-46, -17.0)]
# fillet radius per outline vertex (same order); convex corners soften, the two ramp-clearance chamfers keep their lines
OUTLINE_R = [3, 25, 8, 4, 3, 5, 6, 6, 3, 3, 6, 4]

# ---- keep-outs for windows (centre, radius) and rectangles --------------------------------------------------------
def keepouts(side):
    circ = [((0, 0), 12.5), ((C, 0), 7.0), (RAIL, 7.0), ((-42.5, 12), 5.0), ((-42.5, 34), 5.0), ((137, 5.5), 5.0), ((103, 46), 5.0), ((125, -18.6), 5.5)]
    if side == 'R': circ.append((IDLER, 5.0))
    rect = [(x0 - 3, z0 - 3, x1 + 3, z1 + 3) for (x0, z0, x1, z1) in FLOOR_SLOTS + EDECK_SLOTS_G]
    rect.append((-50, -40, -36.5, 60))                       # bridge corner posts (X -46..-39) + web
    if side == 'L':
        circ.append((DC_PORT[0], DC_PORT[1] + 5.5))
    return circ, rect

MUST_OPEN = {'L': [], 'R': []}

# ---- window rows ------------------------------------------------------------------------------------------------
UP = (17.0, 41.0)       # upper row Z (bottom, top)
LO = (-14.5, 7.5)       # lower row Z

def para(z0, z1, xb0, xb1, top_line=None):
    """Forward-leaning parallelogram: bottom edge [xb0, xb1] at z0, top edge shifted by LEAN*(z1-z0)."""
    d = (z1 - z0) * LEAN
    poly = [(xb0, z0), (xb1, z0), (xb1 + d, z1), (xb0 + d, z1)]
    if top_line:                                           # clip by a sloped top edge (for the wedge nose)
        poly = clip(poly, top_line)
        poly = merge_short(poly, 3.0)
    return poly

def merge_short(poly, min_len):
    """Drop the original corner of any edge shorter than min_len that a clip left behind, so every corner can take the full radius."""
    changed = True
    while changed and len(poly) > 3:
        changed = False
        for i in range(len(poly)):
            a, b = poly[i], poly[(i + 1) % len(poly)]
            if math.hypot(b[0] - a[0], b[1] - a[1]) < min_len:
                # keep the vertex created by the clip (it is the one with the lower z on a top clip); drop the other
                drop = i if a[1] > b[1] else (i + 1) % len(poly)
                # extend the neighbouring edge through the dropped vertex to meet the kept one: simply remove the vertex
                poly = poly[:drop] + poly[drop + 1:]
                changed = True
                break
    return poly

def clip(poly, line):
    """Keep the part of a convex polygon below the line through p0-p1 (i.e. on the side of the plate interior)."""
    (ax, az), (bx, bz) = line
    def side(p): return (bx - ax) * (p[1] - az) - (bz - az) * (p[0] - ax)   # >0 = left of a->b (above for a->b to +x)
    out = []
    for i in range(len(poly)):
        p, q = poly[i], poly[(i + 1) % len(poly)]
        sp, sq = side(p), side(q)
        if sp <= 0: out.append(p)
        if sp * sq < 0:
            t = sp / (sp - sq); out.append((p[0] + t * (q[0] - p[0]), p[1] + t * (q[1] - p[1])))
    return out

def wedge_offset(off):
    """The wedge top edge moved down (inside) by 'off' mm, as a line from x=90 to x=150."""
    ax, az, bx, bz = WEDGE_X0, 50.0, 143.0, WEDGE_Z1
    nx, nz = (bz - az), -(bx - ax); L = math.hypot(nx, nz); nx, nz = nx / L, nz / L     # unit normal pointing down/inside
    if nz > 0: nx, nz = -nx, -nz
    ax, az, bx, bz = ax + nx * off, az + nz * off, bx + nx * off, bz + nz * off
    k = (bz - az) / (bx - ax)
    return ((90.0, az + k * (90.0 - ax)), (150.0, az + k * (150.0 - ax)))

def windows(side):
    g = WEB / math.cos(math.atan(LEAN)) + 0.05             # horizontal gap that gives a WEB-wide slanted web
    w = []
    top = wedge_offset(6.0)
    # rear node: a trapezoid between the bridge posts and the fork-rail boss (rear edge follows the post)
    zr0, zr1 = UP[0], UP[1]
    xr = lambda z: -19.0 - 7.3 + (z - 29.5) * LEAN
    w.append(('U0', [(-36.5, zr0), (xr(zr0), zr0), (xr(zr1), zr1), (-36.5, zr1)]))
    u1 = (-12.0, 16.0)
    w.append(('U1', para(UP[0] + 1.5, UP[1], *u1)))
    if side == 'L':
        # U2, U3 over the motor, then the DC-jack port (round) and the USB-B port (same lean as the windows)
        w.append(('U2', para(UP[0], UP[1], u1[1] + g, 52.5)))
        w.append(('U3', para(UP[0], UP[1], 52.5 + g, 80.5)))
    else:
        # four equal windows from the idler to the wedge
        x0, x1, n = 31.5, 131.0, 4
        wd = (x1 - x0 - (n - 1) * g) / n
        for i in range(n):
            a = x0 + i * (wd + g)
            z0 = UP[0] + (3.5 if i == 0 else 0.0)
            w.append((f'U{i + 2}', para(z0, UP[1], a, a + wd, top if i == n - 1 else None)))
    w.append(('L1', para(LO[0], LO[1], -35.0, -17.8)))
    w.append(('L2', para(LO[0], LO[1], 38.0, 64.0)))
    w.append(('L3', para(LO[0], LO[1], 64.0 + g, 93.0)))
    w.append(('L4', para(LO[0] + 1.5, LO[1], 93.0 + g + 0.45, 121.0)))
    return w

def usb_window():
    z0, z1 = USB_PORT[1], USB_PORT[3]
    return para(z0, z1, USB_PORT[0] - (z1 - z0) * LEAN, USB_PORT[2])

def ports(side):
    return [usb_window()] if side == 'L' else []

# ---- geometry checks ------------------------------------------------------------------------------------------------
def seg_dist(p, a, b):
    ax, az = a; bx, bz = b; px, pz = p
    dx, dz = bx - ax, bz - az; L2 = dx * dx + dz * dz
    t = 0 if L2 == 0 else max(0, min(1, ((px - ax) * dx + (pz - az) * dz) / L2))
    return math.hypot(px - (ax + t * dx), pz - (az + t * dz))

def inside(p, poly):
    x, z = p; c = False
    for i in range(len(poly)):
        (x1, z1), (x2, z2) = poly[i], poly[(i + 1) % len(poly)]
        if (z1 > z) != (z2 > z) and x < (x2 - x1) * (z - z1) / (z2 - z1) + x1: c = not c
    return c

def poly_dist(p, poly):
    d = min(seg_dist(p, poly[i], poly[(i + 1) % len(poly)]) for i in range(len(poly)))
    return -d if inside(p, poly) else d

def rect_poly(r): x0, z0, x1, z1 = r; return [(x0, z0), (x1, z0), (x1, z1), (x0, z1)]

def polys_overlap(a, b):
    if any(inside(p, b) for p in a) or any(inside(p, a) for p in b): return True
    for i in range(len(a)):
        for j in range(len(b)):
            if seg_x(a[i], a[(i + 1) % len(a)], b[j], b[(j + 1) % len(b)]): return True
    return False

def seg_x(p1, p2, p3, p4):
    def o(a, b, c): return (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0])
    d1, d2, d3, d4 = o(p3, p4, p1), o(p3, p4, p2), o(p1, p2, p3), o(p1, p2, p4)
    return (d1 * d2 < 0) and (d3 * d4 < 0)

def min_gap(a, b):
    return min(min(seg_dist(p, b[j], b[(j + 1) % len(b)]) for j in range(len(b)) for p in a),
               min(seg_dist(p, a[j], a[(j + 1) % len(a)]) for j in range(len(a)) for p in b))

def area(poly):
    return abs(sum(poly[i][0] * poly[(i + 1) % len(poly)][1] - poly[(i + 1) % len(poly)][0] * poly[i][1] for i in range(len(poly)))) / 2

def check(side):
    circ, rect = keepouts(side); rep = []
    ws = windows(side)
    for name, poly in ws:
        for (c, r) in circ:
            d = poly_dist(c, poly)
            if d < r: rep.append(f'{name}: {d:.1f} mm from keep-out centre {c} (needs {r})')
        for rr in rect:
            if polys_overlap(poly, rect_poly(rr)): rep.append(f'{name}: overlaps keep-out rect {rr}')
        # outline margin (5 mm from the new outline)
        edge = min(poly_dist(p, NEW_OUTLINE) for p in poly)
        if -edge < 5.0: rep.append(f'{name}: only {-edge:.1f} mm from the outline')
    if side == 'L':
        uw = usb_window()
        for (x0, z0, x1, z1) in FLOOR_SLOTS + EDECK_SLOTS_G:
            if min_gap(uw, rect_poly((x0, z0, x1, z1))) < 3.0: rep.append('USB window too close to a tab slot')
        ws = ws + [('USB', uw)]
    for i in range(len(ws)):
        for j in range(i + 1, len(ws)):
            g = min_gap(ws[i][1], ws[j][1])
            if g < WEB - 0.05: rep.append(f'{ws[i][0]}-{ws[j][0]}: web {g:.1f} mm')
    for (x0, z0, x1, z1, what) in MUST_OPEN[side]:
        pts = [(x0, z0), (x1, z0), (x1, z1), (x0, z1)]
        if not any(all(inside(p, poly) for p in pts) for _, poly in ws): rep.append(f'{what} region not fully open')
    old_area = sum((x1 - x0) * (z1 - z0) - (4 - math.pi) * 16 for (x0, z0, x1, z1) in OLD_WINDOWS)
    new_area = sum(area(p) - 4 * (1 - math.pi / 4) * R_WIN ** 2 * 0.5 for _, p in ws)
    return rep, old_area, new_area

# ---- SVG -------------------------------------------------------------------------------------------------------------
def rounded_path(poly, r):
    """SVG path of a polygon with every corner rounded by r (tangent arcs)."""
    n = len(poly); pts = []
    for i in range(n):
        p0, p1, p2 = poly[i - 1], poly[i], poly[(i + 1) % n]
        v1 = (p0[0] - p1[0], p0[1] - p1[1]); v2 = (p2[0] - p1[0], p2[1] - p1[1])
        l1, l2 = math.hypot(*v1), math.hypot(*v2)
        u1 = (v1[0] / l1, v1[1] / l1); u2 = (v2[0] / l2, v2[1] / l2)
        cosang = max(-1, min(1, u1[0] * u2[0] + u1[1] * u2[1])); ang = math.acos(cosang)
        rr = r[i] if isinstance(r, (list, tuple)) else r
        t = rr / math.tan(ang / 2) if ang > 1e-6 else 0
        t = min(t, l1 * 0.45, l2 * 0.45)
        a = (p1[0] + u1[0] * t, p1[1] + u1[1] * t); b = (p1[0] + u2[0] * t, p1[1] + u2[1] * t)
        cross = u1[0] * u2[1] - u1[1] * u2[0]
        rad = t * math.tan(ang / 2)
        pts.append((a, b, rad, 0 if cross < 0 else 1))
    X = lambda p: f'{p[0]:.2f},{-p[1]:.2f}'
    d = f'M {X(pts[0][1])} '
    for i in range(1, n + 1):
        a, b, rad, sweep = pts[i % n]
        d += f'L {X(a)} A {rad:.2f},{rad:.2f} 0 0 {sweep} {X(b)} '
    return d + 'Z'

def svg_plate(outline, outline_r, wins, holes, extra=''):
    s = f'<path d="{rounded_path(outline, outline_r)}" class="plate"/>'
    for w in wins: s += f'<path d="{rounded_path(w, R_WIN)}" class="win"/>'
    for (c, r) in holes: s += f'<circle cx="{c[0]}" cy="{-c[1]}" r="{r}" class="win"/>'
    return s + extra

def build_svg(path):
    parts = []
    y = 0
    for title, side, new in (('Rev F (now) — left plate, outer face', 'L', False), ('Rev G proposal — left plate', 'L', True), ('Rev G proposal — right plate (idler side)', 'R', True)):
        if new:
            wins = [p for _, p in windows(side)]; outline, orr = NEW_OUTLINE, OUTLINE_R
            holes = [v for k, v in HOLES.items() if k != 'hood_lug']
        else:
            wins = [rect_poly(w) for w in OLD_WINDOWS]; outline, orr = OLD_OUTLINE, [0.01] * len(OLD_OUTLINE)
            holes = list(HOLES.values())
        if side == 'R': holes = holes + [(IDLER, 1.7)]
        sl = FLOOR_SLOTS + (EDECK_SLOTS_G if new else EDECK_SLOTS)
        slots = ''.join(f'<rect x="{x0}" y="{-z1}" width="{x1 - x0}" height="{z1 - z0}" class="win"/>' for (x0, z0, x1, z1) in sl)
        if side == 'L' and not new: slots += f'<path d="{rounded_path(rect_poly(USB_SLOT), 1.2)}" class="win"/>'
        if side == 'L' and new:
            slots += f'<path d="{rounded_path(usb_window(), R_WIN)}" class="win"/>' + f'<circle cx="{DC_PORT[0][0]}" cy="{-DC_PORT[0][1]}" r="{DC_PORT[1]}" class="win"/>'
        bosses = ''.join(f'<circle cx="{c[0]}" cy="{-c[1]}" r="{r}" class="boss"/>' for (c, r) in BOSSES.values())
        mo = ''.join(f'<rect x="{x0}" y="{-z1}" width="{x1 - x0}" height="{z1 - z0}" class="mo"/>' for (x0, z0, x1, z1, _) in MUST_OPEN[side]) if new else ''
        # draw with the car's front on the LEFT for the left plate (as seen from the left), mirrored for the right plate
        flip = 'scale(-1,1)' if side == 'L' else ''
        g = f'<g transform="translate({160 if side == "L" else 60},{y + 70}) {flip}">' + svg_plate(outline, orr, wins, holes, slots + bosses + mo) + '</g>'
        parts.append(f'<text x="10" y="{y + 12}" class="t">{title}</text>' + g)
        y += 105
    css = ('<style>.plate{fill:#3a3f44;stroke:#111;stroke-width:0.3}.win{fill:#f4f1ea;stroke:#111;stroke-width:0.25}'
           '.boss{fill:none;stroke:#e08a2c;stroke-width:0.5}.mo{fill:none;stroke:#2a7fd4;stroke-width:0.4;stroke-dasharray:1.5 1}'
           '.t{font:5px sans-serif;fill:#222}</style>')
    svg = f'<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 220 {y + 10}" width="780" height="{(y + 10) * 780 / 220:.0f}"><rect width="100%" height="100%" fill="#f4f1ea"/>{css}{"".join(parts)}</svg>'
    open(path, 'w').write(svg)

if __name__ == '__main__':
    for s in ('L', 'R'):
        rep, oa, na = check(s)
        print(s, 'issues:', len(rep)); [print('  ', r) for r in rep]
        print(f'   window area old {oa:.0f} mm2, new {na:.0f} mm2')
    build_svg(os.path.join(os.path.dirname(os.path.abspath(__file__)), 'plate_study.svg'))
    print('svg written')

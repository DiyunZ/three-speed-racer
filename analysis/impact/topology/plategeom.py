"""Side-plate P16/P17 geometry in the plate frame (x = car X, y = car Z, mm) as shapely objects, from design/src/styling.py (Rev G)."""
import math, os, sys
import numpy as np
from shapely.geometry import Polygon, Point, box
from shapely.ops import unary_union

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', '..', 'drivetrain'))
import styling as ST


def rounded(pts, radii, seg=6):
    """Closed polygon with each corner filleted (per-vertex radius), densified arcs."""
    n = len(pts); out = []
    for i in range(n):
        p0, p1, p2 = np.array(pts[i - 1], float), np.array(pts[i], float), np.array(pts[(i + 1) % n], float)
        r = radii[i] if isinstance(radii, (list, tuple)) else radii
        u1, u2 = (p0 - p1) / np.linalg.norm(p0 - p1), (p2 - p1) / np.linalg.norm(p2 - p1)
        ang = math.acos(max(-1, min(1, float(u1 @ u2))))
        if r <= 1e-6 or ang > math.pi - 1e-6:
            out.append(tuple(p1)); continue
        t = min(r / math.tan(ang / 2), 0.45 * np.linalg.norm(p0 - p1), 0.45 * np.linalg.norm(p2 - p1)); rr = t * math.tan(ang / 2)
        a, b = p1 + u1 * t, p1 + u2 * t
        bis = (u1 + u2) / np.linalg.norm(u1 + u2); c = p1 + bis * (rr / math.sin(ang / 2))
        a0, a1 = math.atan2(*(a - c)[::-1]), math.atan2(*(b - c)[::-1])
        da = (a1 - a0 + math.pi) % (2 * math.pi) - math.pi
        k = max(2, int(abs(da) / (math.pi / 2) * seg))
        for j in range(k + 1):
            th = a0 + da * j / k; out.append((c[0] + rr * math.cos(th), c[1] + rr * math.sin(th)))
    return out


LONG_SKID = True          # BM4 final: rear skid flat extended forward, gentler chamfer
SKID_FRONT = ((20, -30.6), (30, -24.4), 10)


def outline_pts():
    pts, r = list(ST.NEW_OUTLINE), list(ST.OUTLINE_R)
    if LONG_SKID:
        i = pts.index((12, -30.6)); pts[i] = SKID_FRONT[0]; r[i] = SKID_FRONT[2]
        i = pts.index((20, -24.4)); pts[i] = SKID_FRONT[1]; r[i] = SKID_FRONT[2]
    return pts, r


def outline():
    pts, r = outline_pts()
    return Polygon(rounded(pts, r, seg=10))


DOUBLERS = [(42.0, 6.0, 70.0, 19.0), (90.0, 6.0, 114.0, 17.0)]       # 2 mm outer doublers round both e-deck tab slots (front one below the DC jack)


def round_holes(side='L'):
    h = [(c, r) for k, (c, r) in ST.HOLES.items() if k != 'hood_lug']
    if side in ('R', 'both'): h.append((ST.IDLER, 1.6))
    return h


def holes(side='L', round_holes=True):
    """Through-holes, slots and ports (always void). round_holes=False leaves the round holes out (cut later as true cylinders)."""
    h = [Point(c).buffer(r, 32) for k, (c, r) in ST.HOLES.items() if k != 'hood_lug'] if round_holes else []
    c = 0.15
    h += [box(x0 - c + 1, y0 - c + 1, x1 + c - 1, y1 + c - 1).buffer(1.0, 8) for (x0, y0, x1, y1) in ST.FLOOR_SLOTS + ST.EDECK_SLOTS_G]   # R1 corners
    if side in ('L', 'both'):
        h.append(Polygon(rounded(ST.usb_window(), ST.R_WIN)))
        h.append(Point(ST.DC_PORT[0]).buffer(ST.DC_PORT[1], 32))
    if side in ('R', 'both') and round_holes:
        h.append(Point(ST.IDLER).buffer(1.6, 32))
    return unary_union(h)


def keep_solid():
    """Regions that must stay solid (bosses, screw lands, slot margins, the bridge-post strip) for BOTH plates."""
    cl, rl = ST.keepouts('L'); cr, rr = ST.keepouts('R')
    k = [Point(c).buffer(r, 32) for c, r in cl + cr] + [box(*r) for r in rl + rr]
    k.append(Point(ST.USB_PORT[:2]).buffer(0))
    usb = Polygon(rounded(ST.usb_window(), ST.R_WIN)).buffer(3.0)          # 3 mm frame round the USB window
    k.append(usb)
    return unary_union(k)


def revG_windows(side='L', names=None):
    return unary_union([Polygon(rounded(p, ST.R_WIN)) for n, p in ST.windows(side) if names is None or n in names])


def skid_shoe():
    """2 mm clip-on rear skid shoe (modelled bonded to the plate) under the Rev G rear skid flat x -5..12."""
    return Polygon([(-6.5, -30.6), (13.5, -30.6), (12.0, -32.6), (-5.0, -32.6)])

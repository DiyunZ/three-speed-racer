"""Generates design/cam_guide.html - "Shift Cam Workbook": the hand calculation of the shift cam P12 and the step-by-step drawing sheets
for Fusion. Coordinates are those of the P12 part file's sketches: origin on the servo axis, X right, Y up, mm.
    slot A:  x =  r sin(theta),  y =  r cos(theta)      (theta = cam angle, measured CLOCKWISE from +Y)
    slot B:  x = -r sin(theta),  y = -r cos(theta)      (same recipe, clockwise from -Y)
Run from design/src:  python3 camguide.py"""
import math

TH = {'R': 15.0, '1': 65.0, '2': 115.0, '3': 165.0}; ORDER = ['R', '1', '2', '3']
TARGET = {'A': {'R': 0, '1': 4, '2': 0, '3': -4}, 'B': {'R': 4, '1': 0, '2': -4, '3': 0}}
R0, HW, H = 18.0, 1.75, 4.0          # Rev F: slot 3.5 wide (was 3.3) for FDM clearance round the Ø3 pins
B_, BETA, LEAVE, ARRIVE, TAIL = 0.25, 28.0, 3.0, 19.0, 5.0
VM = 1 / (1 - B_)


def blend(u, b=B_):
    if u <= 0: return 0.0
    if u >= 1: return 1.0
    vm = 1 / (1 - b)
    if u < b: return 0.5 * vm / b * u * u
    if u > 1 - b: return 1 - 0.5 * vm / b * (1 - u) ** 2
    return 0.5 * vm * b + vm * (u - b)


def disp(sl, th):
    th = max(15.0, min(165.0, th))
    for i in range(3):
        a, b = ORDER[i], ORDER[i + 1]
        if TH[a] <= th <= TH[b]:
            u = th - TH[a]; sa, sb = TARGET[sl][a], TARGET[sl][b]
            if sa == sb: return float(sa)
            if abs(sa) > abs(sb): return sa + (sb - sa) * blend((u - LEAVE) / BETA)
            return sa + (sb - sa) * blend((u - ARRIVE) / BETA)
    return float(TARGET[sl]['3'])


def xy(sl, th, r=None):
    r = R0 + disp(sl, th) if r is None else r
    s = 1.0 if sl == 'A' else -1.0
    return (s * r * math.sin(math.radians(th)), s * r * math.cos(math.radians(th)))


def segments(sl):
    segs = []; th = TH['R'] - TAIL
    for i in range(3):
        a, b = ORDER[i], ORDER[i + 1]; sa, sb = TARGET[sl][a], TARGET[sl][b]
        w = (LEAVE, LEAVE + BETA) if abs(sa) > abs(sb) else (ARRIVE, ARRIVE + BETA)
        t0, t1 = TH[a] + w[0], TH[a] + w[1]
        segs += [(th, t0, R0 + sa, R0 + sa), (t0, t1, R0 + sa, R0 + sb)]; th = t1
    segs.append((th, TH['3'] + TAIL, R0 + TARGET[sl]['3'], R0 + TARGET[sl]['3']))
    return segs


SEG = {sl: segments(sl) for sl in 'AB'}

# ---------------------------------------------------------------- svg helpers (construction sheets: 8 px per mm)
S = 8.0; CX, CY = 300.0, 290.0; VW, VH = 600, 580
P = lambda x, y: (CX + S * x, CY - S * y)
f2 = lambda p: '%.1f %.1f' % p


def line(a, b, cls): return '<line x1="%.1f" y1="%.1f" x2="%.1f" y2="%.1f" class="%s"/>' % (*P(*a), *P(*b), cls)
def circle(c, r, cls): return '<circle cx="%.1f" cy="%.1f" r="%.1f" class="%s"/>' % (*P(*c), r * S, cls)
def dot(c, cls='pt', r=3.2): return '<circle cx="%.1f" cy="%.1f" r="%.1f" class="%s"/>' % (*P(*c), r, cls)
def text(c, s, cls='tx', anchor='middle', dx=0, dy=0): return '<text x="%.1f" y="%.1f" class="%s" text-anchor="%s" dominant-baseline="central">%s</text>' % (P(*c)[0] + dx, P(*c)[1] + dy, cls, anchor, s)
def ptext(x, y, s, cls='tx', anchor='start'): return '<text x="%.1f" y="%.1f" class="%s" text-anchor="%s" dominant-baseline="central">%s</text>' % (x, y, cls, anchor, s)
def poly(points, cls): return '<path d="M%s" class="%s"/>' % (' L'.join(f2(P(*p)) for p in points), cls)


def centreline(sl, t0, t1, step=0.5):
    n = max(1, int(round((t1 - t0) / step)))
    return [xy(sl, t0 + (t1 - t0) * i / n) for i in range(n + 1)]


def walls(sl):
    t0, t1 = SEG[sl][0][0], SEG[sl][-1][1]
    c = centreline(sl, t0, t1, 0.5); L, Rr = [], []
    for i in range(len(c)):
        a = c[max(0, i - 1)]; b = c[min(len(c) - 1, i + 1)]
        tx, ty = b[0] - a[0], b[1] - a[1]; n = math.hypot(tx, ty); tx /= n; ty /= n
        L.append((c[i][0] - ty * HW, c[i][1] + tx * HW)); Rr.append((c[i][0] + ty * HW, c[i][1] - tx * HW))
    return c, L, Rr


def slot_outline(sl, cls):
    c, L, Rr = walls(sl)
    d = 'M' + f2(P(*L[0])) + ' ' + ' '.join('L' + f2(P(*p)) for p in L[1:])
    d += ' A%.1f %.1f 0 0 1 %s ' % (HW * S, HW * S, f2(P(*Rr[-1])))
    d += ' '.join('L' + f2(P(*p)) for p in Rr[::-1][1:])
    d += ' A%.1f %.1f 0 0 1 %s Z' % (HW * S, HW * S, f2(P(*L[0])))
    return '<path d="%s" class="%s"/>' % (d, cls)


def ray(sl, th, label=True, cls='cn', lab_r=30.4, tcls='tx'):
    p = xy(sl, th); out = [line((0, 0), p, cls)]
    if label:
        out.append(line(xy(sl, th, math.hypot(*p) + 0.6), xy(sl, th, lab_r - 2.2), 'lead'))
        out.append(text(xy(sl, th, lab_r), '%g°' % th, tcls))
    return ''.join(out)


def base(axes=True, circles=(14, 18, 22), minor=(), outer=True):
    out = []
    if axes: out += [line((-34, 0), (34, 0), 'ax'), line((0, -34), (0, 34), 'ax'), text((35.2, 0), 'X', 'tx', 'start'), text((0, 35.0), 'Y', 'tx')]
    if outer: out.append(circle((0, 0), 27, 'ln'))
    for r in minor: out.append(circle((0, 0), r, 'cn2'))
    for r in circles: out.append(circle((0, 0), r, 'cn'))
    return ''.join(out)


def svg(body, label, vw=VW, vh=VH, cls=''):
    return '<div class="figwrap %s"><svg viewBox="0 0 %d %d" role="img" aria-label="%s">%s</svg></div>' % (cls, vw, vh, label, body)


MINOR = (14 + 2 / 3.0, 16.0, 17 + 1 / 3.0, 18 + 2 / 3.0, 20.0, 21 + 1 / 3.0)


def trans_thetas(sl): return [[t0 + (t1 - t0) * k / 4.0 for k in range(5)] for (t0, t1, r0, r1) in SEG[sl] if r0 != r1]
def break_thetas(sl): return sorted(set([s[0] for s in SEG[sl]] + [SEG[sl][-1][1]]))


# ---------------------------------------------------------------- construction sheets
def fig_c1():
    b = base(minor=MINOR)
    b += line((0, 0), (0, 27), 'ref') + line((0, 0), (0, -27), 'ref')
    for r, a in ((14, 205), (18, 222), (22, 240)):
        b += text((r * math.cos(math.radians(a)), r * math.sin(math.radians(a))), 'R%d' % r, 'txb halo')
    b += text((27 * math.cos(math.radians(318)), 27 * math.sin(math.radians(318))), 'Ø54', 'txb', 'start', dx=8, dy=8)
    arc = [(11 * math.sin(math.radians(t)), 11 * math.cos(math.radians(t))) for t in range(0, 49, 4)]
    b += poly(arc, 'acl') + line((0, 0), xy('A', 48, 26), 'acl') + text(xy('A', 25, 13.4), 'θ', 'txa halo') + dot((0, 0), 'ptk', 2.5)
    arcb = [(-11 * math.sin(math.radians(t)), -11 * math.cos(math.radians(t))) for t in range(0, 49, 4)]
    b += poly(arcb, 'bcl') + line((0, 0), xy('B', 48, 26), 'bcl') + text(xy('B', 25, 13.4), 'θ', 'txb2 halo')
    b += ptext(590, 22, 'slot A: θ clockwise from +Y', 'txa', 'end') + ptext(10, 560, 'slot B: θ clockwise from −Y', 'txb2')
    b += ptext(10, 22, '9 construction circles', 'txb') + ptext(10, 40, 'R14 · 14.67 · 16 · 17.33 · 18', 'tx') + ptext(10, 56, '18.67 · 20 · 21.33 · 22', 'tx')
    return svg(b, 'Outline of the 54 mm disc, nine construction circles and the angle convention for both slots')


def dwell_arcs(sl, cls):
    out = ''
    for (t0, t1, r0, r1) in SEG[sl]:
        if r0 == r1: out += poly(centreline(sl, t0, t1), cls)
    return out


def fig_c2():
    b = base()
    for th in break_thetas('A'): b += ray('A', th) + dot(xy('A', th), 'pt')
    b += dwell_arcs('A', 'ac')
    for (t0, t1, r0, r1) in SEG['A']:
        if r0 == r1: b += text(xy('A', (t0 + t1) / 2, r0 + (3.0 if r0 >= 22 else -2.9)), 'R%g' % r0, 'txa halo')
    return svg(b, 'Slot A: eight rays at the break angles and the four dwell arcs')


def fig_c3():
    b = base(minor=MINOR)
    for g in trans_thetas('A'):
        for k, th in enumerate(g): b += ray('A', th, tcls='txb' if k in (0, 4) else 'tx', lab_r=30.4 if k % 2 == 0 else 32.9)
    b += dwell_arcs('A', 'done2')
    for g in trans_thetas('A'):
        b += poly(centreline('A', g[0], g[-1], 0.25), 'ac')
        for th in g: b += dot(xy('A', th), 'pt')
    for r, a in zip(MINOR, (187, 209, 228, 247, 266, 285)):
        b += text((-r * math.sin(math.radians(a - 180)), -r * math.cos(math.radians(a - 180))), ('R%.2f' % r) if abs(r - round(r)) > 0.01 else 'R%d' % round(r), 'tx halo')
    return svg(b, 'Slot A: three transitions, each a spline through five points that sit on the construction circles')


def fig_c4():
    c, L, Rr = walls('A')
    b = base(circles=()) + poly(c, 'cnl')
    for th in range(10, 171, 8): b += '<circle cx="%.1f" cy="%.1f" r="%.1f" class="env"/>' % (*P(*xy('A', th)), HW * S)
    b += slot_outline('A', 'ac')
    b += line(xy('A', 115, R0 - HW - 3.5), xy('A', 115, R0 + HW + 4.2), 'dim') + dot(xy('A', 115, R0 - HW), 'ptk', 2.2) + dot(xy('A', 115, R0 + HW), 'ptk', 2.2) + text(xy('A', 115, R0 + HW + 6.6), '3.5', 'txb halo')
    b += text((-1.0, xy('A', 10)[1]), 'end arc R1.75', 'txb halo', 'end') + text((-0.4, xy('A', 170)[1]), 'end arc R1.75', 'txb halo', 'end')
    b += ptext(10, 22, 'thin circles: the Ø3.5 envelope (pin + clearance)', 'tx') + ptext(10, 40, 'dash-dot: centre line (construction)', 'tx')
    return svg(b, 'Slot A: the centre line offset by 1.75 mm to both sides and closed with two end arcs; the walls are the envelope of the pin circles')


def fig_c5():
    b = base(minor=MINOR) + slot_outline('A', 'done')
    for g in trans_thetas('B'):
        for k, th in enumerate(g): b += ray('B', th, cls='cnb', tcls='txb' if k in (0, 4) else 'tx', lab_r=30.4 if k % 2 == 0 else 32.9)
    for th in (SEG['B'][0][0], SEG['B'][-1][1]): b += ray('B', th, cls='cnb', tcls='txb')
    b += dwell_arcs('B', 'ac2')
    for g in trans_thetas('B'):
        b += poly(centreline('B', g[0], g[-1], 0.25), 'ac2')
        for th in g: b += dot(xy('B', th), 'pt')
    for th in (SEG['B'][0][0], SEG['B'][-1][1]): b += dot(xy('B', th), 'pt')
    for (t0, t1, r0, r1) in SEG['B']:
        if r0 == r1 and t1 - t0 > 7: b += text(xy('B', (t0 + t1) / 2, r0 - 2.9), 'R%g' % r0, 'txb2 halo')
    return svg(b, 'Slot B drawn the same way on the left half, angles measured clockwise from the negative Y axis')


def fig_c6():
    b = base(circles=()) + slot_outline('A', 'ac') + slot_outline('B', 'ac2')
    b += circle((0, 0), 3.8, 'ln') + circle((0, 0), 9.0, 'hid') + circle((8.5, 0), 0.75, 'ln') + circle((-8.5, 0), 0.75, 'ln')
    for sl, cls in (('A', 'txa halo'), ('B', 'txb2 halo')):
        for k in ORDER:
            r = R0 + TARGET[sl][k]; b += dot(xy(sl, TH[k], r), 'ptk', 2.8)
            b += text(xy(sl, TH[k], r + (3.5 if TARGET[sl][k] <= 0 else -3.5)), k, cls)
    b += text((0, 5.9), 'Ø7.6', 'txb halo') + text((8.5, 2.9), '2 × Ø1.0', 'txb halo', dx=6) + text((0, -6.4), 'Ø18 × 1.5 under', 'txb halo')
    b += text((27 * math.cos(math.radians(318)), 27 * math.sin(math.radians(318))), 'Ø54 × 4', 'txb', 'start', dx=8, dy=8)
    top = xy('A', 10); hw = top[0] - HW
    b += line((-hw, top[1]), (hw, top[1]), 'dim') + line((-hw, top[1] - 0.9), (-hw, top[1] + 0.9), 'dim') + line((hw, top[1] - 0.9), (hw, top[1] + 0.9), 'dim') + line((0, top[1]), (0, top[1] + 4.6), 'lead') + text((0, top[1] + 6.0), '2.75 wall', 'txb halo')
    return svg(b, 'The finished disc: both slots, bore, horn screw pilots, underside relief and where each pin sits in R, 1, 2 and 3')


# ---------------------------------------------------------------- calculation figures
def fig_timing():
    X = lambda d: 70 + 10.0 * d
    b = ''
    for d0, d1 in ((0, LEAVE), (ARRIVE + BETA, 50)): b += '<rect x="%.1f" y="30" width="%.1f" height="104" class="dwell"/>' % (X(d0), X(d1) - X(d0))
    b += '<rect x="%.1f" y="40" width="%.1f" height="30" class="barL"/>' % (X(LEAVE), X(LEAVE + BETA) - X(LEAVE)) + ptext(X(LEAVE) + 10, 55, 'leaving  ±4 → 0', 'txb')
    b += '<rect x="%.1f" y="92" width="%.1f" height="30" class="barA"/>' % (X(ARRIVE), X(ARRIVE + BETA) - X(ARRIVE)) + ptext(X(LEAVE + BETA) + 10, 107, 'arriving  0 → ±4', 'txb')
    b += '<line x1="%.1f" y1="150" x2="%.1f" y2="150" class="axk"/>' % (X(0), X(50))
    for d in (0, LEAVE, ARRIVE, LEAVE + BETA, ARRIVE + BETA, 50):
        b += '<line x1="%.1f" y1="146" x2="%.1f" y2="154" class="axk"/>' % (X(d), X(d)) + ptext(X(d), 168, '%g°' % d, 'tx', 'middle')
        if d not in (0, 50): b += '<line x1="%.1f" y1="30" x2="%.1f" y2="146" class="cn"/>' % (X(d), X(d))
    n0, n1 = LEAVE + BETA * 0.6875, ARRIVE + BETA * 0.3125
    b += '<rect x="%.1f" y="78" width="%.1f" height="7" class="neutral"/>' % (X(n0), X(n1) - X(n0)) + ptext((X(n0) + X(n1)) / 2, 196, 'neutral %.2f° … %.2f°: no dog engaged' % (n0, n1), 'txa', 'middle')
    b += '<line x1="%.1f" y1="85" x2="%.1f" y2="186" class="lead"/>' % ((X(n0) + X(n1)) / 2, (X(n0) + X(n1)) / 2)
    b += ptext(X(0), 18, 'Δ = θ − previous detent', 'tx') + ptext(X(50), 18, 'next detent', 'tx', 'end')
    return svg(b, 'Timing inside one 50 degree step: the leaving sleeve moves from 3 to 31 degrees, the arriving sleeve from 19 to 47 degrees', 640, 210, 'wide')


def fig_law():
    b = ''
    X1 = lambda u: 60 + 220 * u; Y1 = lambda v: 215 - 105 * v
    b += '<path d="M%.1f %.1f L%.1f %.1f L%.1f %.1f L%.1f %.1f Z" class="trap"/>' % (X1(0), Y1(0), X1(B_), Y1(VM), X1(1 - B_), Y1(VM), X1(1), Y1(0))
    b += '<line x1="%.1f" y1="%.1f" x2="%.1f" y2="%.1f" class="axk"/>' % (X1(0), Y1(0), X1(1) + 12, Y1(0)) + '<line x1="%.1f" y1="%.1f" x2="%.1f" y2="%.1f" class="axk"/>' % (X1(0), Y1(0), X1(0), Y1(1.55))
    for u, lab in ((0, '0'), (B_, '¼'), (1 - B_, '¾'), (1, '1')): b += '<line x1="%.1f" y1="%.1f" x2="%.1f" y2="%.1f" class="axk"/>' % (X1(u), Y1(0) - 4, X1(u), Y1(0) + 4) + ptext(X1(u), Y1(0) + 17, lab, 'tx', 'middle')
    b += ptext(X1(0) - 8, Y1(VM), '4/3', 'tx', 'end') + ptext(X1(0) - 8, Y1(0), '0', 'tx', 'end')
    b += ptext(X1(0.5), Y1(0.62), 'area = 1', 'txb', 'middle') + ptext(X1(0), 28, 'velocity  f′(u)', 'txb') + ptext(X1(1) + 16, Y1(0) + 17, 'u', 'tx')
    X2 = lambda u: 380 + 220 * u; Y2 = lambda v: 215 - 160 * v
    b += '<line x1="%.1f" y1="%.1f" x2="%.1f" y2="%.1f" class="axk"/>' % (X2(0), Y2(0), X2(1) + 12, Y2(0)) + '<line x1="%.1f" y1="%.1f" x2="%.1f" y2="%.1f" class="axk"/>' % (X2(0), Y2(0), X2(0), Y2(1.1))
    b += '<path d="M%s" class="ac"/>' % ' L'.join('%.1f %.1f' % (X2(i / 100.0), Y2(blend(i / 100.0))) for i in range(101))
    for u, lab, fl in ((0, '0', ''), (0.25, '¼', '1/6'), (0.5, '½', '1/2'), (0.75, '¾', '5/6'), (1, '1', '1')):
        b += '<line x1="%.1f" y1="%.1f" x2="%.1f" y2="%.1f" class="axk"/>' % (X2(u), Y2(0) - 4, X2(u), Y2(0) + 4) + ptext(X2(u), Y2(0) + 17, lab, 'tx', 'middle')
        b += '<circle cx="%.1f" cy="%.1f" r="3.4" class="pt"/>' % (X2(u), Y2(blend(u)))
        if fl: b += ptext(X2(u) - 9, Y2(blend(u)) - 10, fl, 'txb', 'end')
    b += ptext(X2(0), 28, 'displacement  f(u)', 'txb') + ptext(X2(1) + 16, Y2(0) + 17, 'u', 'tx')
    return svg(b, 'The motion law: a trapezoidal velocity profile of height four thirds and the displacement curve with its values at the quarter points', 640, 250, 'wide')


CH = dict(x0=64.0, x1=964.0, y0=44.0, y1=304.0)
def _cx(th): return CH['x0'] + (CH['x1'] - CH['x0']) * th / 180.0
def _cy(s): return (CH['y0'] + CH['y1']) / 2 - 26.0 * s


def fig_disp():
    b = ''
    for s_ in (-4, -2, 0, 2, 4):
        b += '<line x1="%.1f" y1="%.1f" x2="%.1f" y2="%.1f" class="%s"/>' % (_cx(0), _cy(s_), _cx(180), _cy(s_), 'grid0' if s_ == 0 else 'grid')
        b += ptext(_cx(0) - 10, _cy(s_), ('+%d' % s_) if s_ > 0 else ('%d' % s_).replace('-', '−'), 'tx', 'end')
    for th in range(0, 181, 30): b += ptext(_cx(th), CH['y1'] + 18, '%d°' % th, 'tx', 'middle') + '<line x1="%.1f" y1="%.1f" x2="%.1f" y2="%.1f" class="axk"/>' % (_cx(th), CH['y1'], _cx(th), CH['y1'] + 5)
    for k in ORDER:
        b += '<line x1="%.1f" y1="%.1f" x2="%.1f" y2="%.1f" class="det"/>' % (_cx(TH[k]), CH['y0'] - 8, _cx(TH[k]), CH['y1'])
        b += ptext(_cx(TH[k]), CH['y0'] - 20, {'R': 'R · 15°', '1': '1st · 65°', '2': '2nd · 115°', '3': '3rd · 165°'}[k], 'txb', 'middle')
    for sl, cls in (('A', 'sA'), ('B', 'sB')):
        pts = [(10 + 0.25 * i, disp(sl, 10 + 0.25 * i)) for i in range(641)]
        b += '<path d="M%s" class="%s"/>' % (' L'.join('%.1f %.1f' % (_cx(t), _cy(s_)) for t, s_ in pts), cls)
    b += ptext(_cx(170) + 8, _cy(-4), 'sleeve A', 'txb') + ptext(_cx(170) + 8, _cy(0), 'sleeve B', 'txb')
    b += ptext(_cx(0) - 10, CH['y0'] - 20, 's, mm', 'tx', 'end') + ptext(_cx(180), CH['y1'] + 36, 'cam angle θ', 'tx', 'end')
    b += '<g id="xh" visibility="hidden"><line id="xh-l" x1="0" x2="0" y1="%.1f" y2="%.1f" class="xh"/><circle id="xh-a" r="4.5" class="mA"/><circle id="xh-b" r="4.5" class="mB"/></g>' % (CH['y0'] - 8, CH['y1'])
    b += '<rect id="hit" x="%.1f" y="%.1f" width="%.1f" height="%.1f" fill="transparent"/>' % (_cx(0), CH['y0'] - 8, _cx(180) - _cx(0), CH['y1'] - CH['y0'] + 8)
    return '<div class="figwrap wide chart" id="chart"><svg viewBox="0 0 1040 350" role="img" aria-label="Displacement diagram: sleeve A and sleeve B travel in millimetres against cam angle from 10 to 170 degrees">%s</svg><div class="tip" id="tip" hidden></div></div>' % b


# ---------------------------------------------------------------- tables
def f3(v): return ('%.2f' % v).replace('-', '−')
def sg(v): return '0' if v == 0 else ('+%d' % v if v > 0 else '−%d' % abs(v))


def gear_table():
    out = ''
    for k, nm in zip(ORDER, ('Reverse', '1st', '2nd', '3rd')):
        a, b = TARGET['A'][k], TARGET['B'][k]
        out += '<tr><td>%s</td><td class="num">%g°</td><td class="num">%s</td><td class="num">%s</td><td class="num">%g</td><td class="num">%g</td><td>%s</td></tr>' % (nm, TH[k], sg(a), sg(b), R0 + a, R0 + b, 'sleeve ' + ('A' if a else 'B'))
    return out


def step_table():
    out = ''
    for i in range(3):
        a, b = ORDER[i], ORDER[i + 1]; cells = {}
        for sl in 'AB':
            sa, sb = TARGET[sl][a], TARGET[sl][b]; lv = abs(sa) > abs(sb); w0 = TH[a] + (LEAVE if lv else ARRIVE)
            cells['L' if lv else 'A'] = ('%s: %s → %s' % (sl, sg(sa), sg(sb)), '%g° – %g°' % (w0, w0 + BETA))
        out += '<tr><td>%s → %s</td><td>%s</td><td class="num">%s</td><td>%s</td><td class="num">%s</td></tr>' % (a, b, cells['L'][0], cells['L'][1], cells['A'][0], cells['A'][1])
    return out


def seg_table(sl):
    out = ''
    for (t0, t1, r0, r1) in SEG[sl]:
        out += '<tr><td class="num">%g° – %g°</td><td class="num">%s</td><td>%s</td></tr>' % (t0, t1, ('R%g' % r0) if r0 == r1 else ('R%g → R%g' % (r0, r1)), 'dwell arc' if r0 == r1 else 'transition, 5-point spline')
    return out


def point_table(sl):
    out = ''
    for gi, g in enumerate(trans_thetas(sl)):
        for k, th in enumerate(g):
            r = R0 + disp(sl, th); x, y = xy(sl, th)
            out += '<tr%s><td class="num">T%d</td><td class="num">%g°</td><td class="num">%s</td><td class="num">%s</td><td class="num">%s</td><td>%s</td></tr>' % (
                ' class="sep"' if k == 0 and gi else '', gi + 1, th, f3(r), f3(x), f3(y), 'arc end' if k in (0, 4) else 'on R%s' % f3(r))
    return out


def law_table():
    out = ''
    for u in (0, 0.125, 0.25, 0.5, 0.75, 0.875, 1):
        ph = 'rest' if u in (0, 1) else ('knee' if u in (0.25, 0.75) else ('accelerating' if u < 0.25 else ('decelerating' if u > 0.75 else 'constant velocity')))
        out += '<tr><td class="num">%g</td><td class="num">%.4f</td><td class="num">%.3f</td><td>%s</td></tr>' % (u, blend(u), H * blend(u), ph)
    return out


# ---------------------------------------------------------------- checks (every number quoted in the text is computed here)
def checks():
    beta = math.radians(BETA); rp = H * VM / beta; rpp = H * (VM / B_) / beta ** 2
    c = dict(rp=rp, rpp=rpp, r_knee14=14 + H * 0.5 * VM * B_, r_knee18=18 + H * 0.5 * VM * B_)
    c['a14'] = math.degrees(math.atan(rp / c['r_knee14'])); c['a18'] = math.degrees(math.atan(rp / c['r_knee18']))
    c['rho14'] = 196 / (rpp - 14); c['rho18i'] = 324 / (rpp + 18); c['rho18o'] = 324 / (rpp - 18); c['rho22'] = 484 / (rpp + 22)
    c['n0'] = LEAVE + BETA * 0.6875; c['n1'] = ARRIVE + BETA * 0.3125
    b0, be0 = 0.15, math.radians(24.0); vm0 = 1 / (1 - b0); rp0 = H * vm0 / be0; rpp0 = H * (vm0 / b0) / be0 ** 2          # the rev E8 law, for the comparison
    c['old'] = dict(a=math.degrees(math.atan(rp0 / (14 + H * 0.5 * vm0 * b0))), rho14=196 / (rpp0 - 14), rho18i=324 / (rpp0 + 18))
    amax, rmin = 0.0, 1e9                                                                                                    # numeric cross-check
    for sl in 'AB':
        th = 10.0
        while th <= 170.0:
            h = 0.01; r = R0 + disp(sl, th); r1 = (disp(sl, th + h) - disp(sl, th - h)) / (2 * math.radians(h)); r2 = (disp(sl, th + h) - 2 * disp(sl, th) + disp(sl, th - h)) / math.radians(h) ** 2
            amax = max(amax, math.degrees(math.atan(abs(r1) / r))); k = (r * r + 2 * r1 * r1 - r * r2) / (r * r + r1 * r1) ** 1.5
            if abs(k) > 1e-9: rmin = min(rmin, abs(1 / k))
            th += 0.05
    assert abs(amax - c['a14']) < 0.1 and abs(rmin - c['rho14']) < 0.05, (amax, rmin, c)
    return c


def example(sl, th):
    """A worked example as plain text for a formula block; every number is computed."""
    t = max(15.0, min(165.0, th)); i = 2 if t >= 115 else (1 if t >= 65 else 0); a, b = ORDER[i], ORDER[i + 1]
    D = t - TH[a]; sa, sb = TARGET[sl][a], TARGET[sl][b]; lv = abs(sa) > abs(sb); st = LEAVE if lv else ARRIVE
    u = (D - st) / BETA; f = blend(u); s = sa + (sb - sa) * f; r = R0 + s; x, y = xy(sl, th); m = lambda v: ('%s' % v).replace('-', '−')
    if u < B_: fl = 'f = (8/3)·%.4f² = <b>%.4f</b>' % (u, f)
    elif u > 1 - B_: fl = 'f = 1 − (8/3)·(1 − %.4f)² = <b>%.4f</b>' % (u, f)
    else: fl = 'f = 1/6 + (4/3)·(%.4f − 0.25) = <b>%.4f</b>' % (u, f)
    k = '' if sl == 'A' else '−'
    return '\n'.join(['step %s → %s        Δ = %g − %g = %g°' % (a, b, th, TH[a], D),
                      '%s: %s → %s, %s' % (sl, sg(sa), sg(sb), 'leaving (starts at Δ = 3°)' if lv else 'arriving (starts at Δ = 19°)'),
                      'u = (%g − %g)/28 = %.4f' % (D, st, u), fl,
                      's = %s + (%s)·%.4f = %s mm' % (sg(sa), sg(sb - sa), f, m('%.3f' % s)),
                      'r = 18 + (%s) = <b>%.3f</b>' % (m('%.3f' % s), r),
                      'x = %s%.3f·sin %g° = <b>%s</b>' % (k, r, th, m('%.2f' % x)),
                      'y = %s%.3f·cos %g° = <b>%s</b>' % (k, r, th, m('%.2f' % y))])


def build():
    c = checks(); html = open('camguide_page.html').read()
    css = open('page.css').read().split('/* title block */')[0] + open('camguide.css').read()
    rep = {'{CSS}': css, '{GEARS}': gear_table(), '{STEPS}': step_table(), '{LAW}': law_table(), '{F_TIMING}': fig_timing(), '{F_LAW}': fig_law(), '{F_DISP}': fig_disp(),
           '{C1}': fig_c1(), '{C2}': fig_c2(), '{C3}': fig_c3(), '{C4}': fig_c4(), '{C5}': fig_c5(), '{C6}': fig_c6(),
           '{SEG_A}': seg_table('A'), '{SEG_B}': seg_table('B'), '{PT_A}': point_table('A'), '{PT_B}': point_table('B'),
           '{EX1}': example('A', 41), '{EX2}': example('B', 131), '{EX3}': example('B', 143),
           '{A14}': '%.1f' % c['a14'], '{A18}': '%.1f' % c['a18'], '{RP}': '%.2f' % c['rp'], '{RPP}': '%.1f' % c['rpp'], '{TQ}': '%.0f' % (2 * c['rp']),
           '{RHO14}': '%.2f' % c['rho14'], '{RHO18I}': '%.2f' % c['rho18i'], '{RHO18O}': '%.2f' % c['rho18o'], '{RHO22}': '%.2f' % c['rho22'], '{WALLR}': '%.2f' % (c['rho14'] - HW),
           '{N0}': '%.2f' % c['n0'], '{N1}': '%.2f' % c['n1'], '{NW}': '%.1f' % (c['n1'] - c['n0']), '{NARROW}': '%.2f' % (2 * HW * math.cos(math.radians(c['a14']))),
           '{OA}': '%.1f' % c['old']['a'], '{ORHO14}': '%.2f' % c['old']['rho14'], '{ORHO18}': '%.2f' % c['old']['rho18i'],
           '{X0}': '%.1f' % CH['x0'], '{X1}': '%.1f' % CH['x1'], '{YM}': '%.1f' % ((CH['y0'] + CH['y1']) / 2)}
    for k, v in rep.items(): html = html.replace(k, v)
    import re
    left = sorted(set(re.findall(r'\{[A-Z][A-Z0-9_]*\}', html))); assert not left, left
    open('../cam_guide.html', 'w').write(html)
    # local preview only: the artifact host adds this skeleton at publish time, a bare file served locally has no charset
    open('../cam_guide_preview.html', 'w').write('<!doctype html><html><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1,viewport-fit=cover"><style>body{margin:0}img{max-width:100%}[hidden]{display:none!important}</style></head><body>' + html + '</body></html>')
    print('written %d KB' % (len(html) // 1024)); print({k: round(v, 3) for k, v in c.items() if not isinstance(v, dict)}, c['old'])


if __name__ == '__main__':
    import params as _P                      # the page parameters must describe the same cam
    for sl in 'AB':
        for i in range(0, 1601): assert abs(_P.disp(sl, 10 + 0.1 * i) - disp(sl, 10 + 0.1 * i)) < 1e-12
    build()

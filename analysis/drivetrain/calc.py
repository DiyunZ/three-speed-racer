"""Performance numbers for the final ratios."""
import math
from params import P, gears, KIT
W0 = 250 * 2 * math.pi / 60; TS = 0.0785; RW = 0.0335; G = 9.81; J_OUT = 2.0e-4
ETA1 = 0.88; ETA2 = ETA1 ** 2   # reverse runs through two meshes (17T -> idler -> 41T)
F_NOM = 0.16            # Rev E3: level-floor drag with the front rollers on ball bearings (was 0.25 N on plain M3 threads)
M_CAR = 0.673          # Rev G: TA kit masses 389 g + 284 g from the Fusion volumes (front fascia +2 g, shorter screws -3 g, P01 windows +0.6 g)
RAT = [gears['1']['ratio'], gears['2']['ratio'], gears['3']['ratio']]
GR = gears['R']['ratio']

def force(Gi, v, eta=ETA1, volt=1.0):
    return eta * Gi * max(0.0, TS * volt * (1 - Gi * v / RW / (W0 * volt))) / RW

def sim(Glist, m=M_CAR, Fres=F_NOM, eta=ETA1, dist=8.0, t_shift=0.35, start=0, volt=1.0, trace=False):
    g = start; v = x = t = 0.0; dt = 0.001; shifting = 0.0; tr = []; shifts = []
    while x < dist and t < 90:
        if shifting > 0:
            a = -Fres / m if v > 0 else 0.0; shifting -= dt
        else:
            Gi = Glist[g]; F = force(Gi, v, eta, volt)
            a = (F - Fres) / (m + J_OUT * Gi**2 / RW**2)
            if g + 1 < len(Glist) and force(Glist[g + 1], v, eta, volt) >= F:
                g += 1; shifting = t_shift; shifts.append((round(t, 2), round(x, 3), round(v, 3)))
        v = max(0.0, v + a * dt); x += v * dt; t += dt
        if trace and int(t * 1000) % 20 == 0: tr.append((round(x, 3), round(v, 4), round(t, 2)))
    return dict(t=t, v_end=v, v_avg=dist / t, shifts=shifts, trace=tr)

SENS_F = (0.12, 0.16, 0.20, 0.25, 0.30)
res = {}
# 2026-09-30: shifts happen only at standstill (no synchroniser, no shift under load). The speed run is shifted to 3rd before the
# start and runs in 3rd: faster than 2nd -> 3rd on the move (0.35 s motor cut) in every voltage / drag case of the table below.
START = 2
res['scen'] = {
    'nominal':   dict(label='nominal · 6.0 V · 0.16 N', **sim(RAT, start=START, trace=True)),
    'favorable': dict(label='favourable · 6.6 V · 0.12 N', **sim(RAT, start=START, volt=1.1, Fres=0.12, trace=True)),
    'adverse':   dict(label='adverse · 5.4 V · 0.26 N', **sim(RAT, start=START, volt=0.9, Fres=0.26, trace=True)),
}
res['moving_shift'] = sim(RAT, start=1)          # old plan, kept for comparison: 2nd -> 3rd at 0.44 s with a 0.35 s coast
res['start1'] = sim(RAT, start=0)
res['sens'] = {(vv, ff): sim(RAT, start=START, volt=vv / 6.0, Fres=ff)['v_avg'] for vv in (5.4, 6.0, 6.6, 7.2) for ff in SENS_F}
# top speeds
def vtop(Gi, Fres=F_NOM, eta=ETA1):
    k = Fres * RW / (eta * TS); return (RW * W0 / Gi) * (1 - k / Gi)
res['vtop'] = [vtop(g) for g in RAT]; res['vnl'] = [RW * W0 / g for g in RAT]
res['fstall'] = [force(g, 0) for g in RAT] + [force(GR, 0, ETA2)]
# strength
crr = 0.03; th = math.radians(15)
def ramp_force(mp): return (M_CAR + mp) * G * (math.sin(th) + crr * math.cos(th))
F1 = ramp_force(1.0)
res['ramp'] = dict(F=F1, stall=res['fstall'][0], sf=res['fstall'][0] / F1, load=F1 / res['fstall'][0],
                   v=(RW * W0 / RAT[0]) * (1 - F1 / res['fstall'][0]))
res['ramp']['t80'] = 0.8 / res['ramp']['v']
res['ramp']['I'] = 0.16 + res['ramp']['load'] * (1.5 - 0.16)
res['ramp']['mp_max'] = 0.85 * res['fstall'][0] / (G * (math.sin(th) + crr * math.cos(th))) - M_CAR
# Rev E2: statics on the ramp with the announced 1 kg weight (dia 52.15 x 71.23, CG ~32 mm above its base) in the seat at X = 45
WB = 125.0; X_CAR, H_CAR = 61.6, 41.7            # car CG ahead of the rear axle / above ground, from the mass table (mm)
PAY = dict(d=52.15, h=71.23, hook=32.0, cg=32.0, x=45.0, seat=33.6 + 59.0)
PAY['h_cg'] = PAY['seat'] + PAY['cg']
_mom = M_CAR * (X_CAR * math.cos(th) - H_CAR * math.sin(th)) + 1.0 * (PAY['x'] * math.cos(th) - PAY['h_cg'] * math.sin(th))      # kg*mm about the rear contact
_nf = _mom * G / WB; _nt = (M_CAR + 1.0) * G * math.cos(th)
res['ramp']['rear_share'] = 1 - _nf / _nt
res['ramp']['mu_need'] = F1 / (_nt - _nf)
res['ramp']['a_lift'] = _mom / (M_CAR * H_CAR + 1.0 * PAY['h_cg'])                                  # acceleration (g) at which the front rollers unload
res['ramp']['a_launch'] = (res['fstall'][0] - F1) / ((M_CAR + 1.0) + J_OUT * RAT[0]**2 / RW**2) / G   # full-throttle launch in 1st on the ramp (g)
res['ramp']['tip_deg'] = math.degrees(math.atan(PAY['d'] / 2 / PAY['cg']))
res['pay'] = PAY
# 2026-09-30 audit: tip angle of the whole loaded car (about the rear tyre contact), and what holding still on the 15 deg slope needs
_xc = (M_CAR * X_CAR + 1.0 * PAY['x']) / (M_CAR + 1.0); _hc = (M_CAR * H_CAR + 1.0 * PAY['h_cg']) / (M_CAR + 1.0)
res['ramp']['tip_car_deg'] = math.degrees(math.atan(_xc / _hc))
res['ramp']['hold'] = (M_CAR + 1.0) * G * (math.sin(th) - crr * math.cos(th))   # net downhill pull with the car standing on the slope
# agility
fwd = sim([RAT[1]], dist=1.35)['t']; rev = sim([GR], dist=1.35, eta=ETA2)['t']
res['agility'] = dict(fwd=fwd, rev=rev, cycle=fwd + rev + 2 * (0.2 + 0.5), n=60 / (fwd + rev + 2 * 0.7))
res['agility']['n_2s'] = 60 / (fwd + rev + 2 * 2.0)          # same legs with a slow 2 s stop
fwd1 = sim([RAT[0]], dist=1.35)['t']
res['agility']['cycle_1R'] = fwd1 + rev + 2 * (0.2 + 0.35); res['agility']['n_1R'] = 60 / res['agility']['cycle_1R']
# Lewis
YL = {13: .261, 17: .303, 18: .309, 29: .356, 36: .377, 41: .392, 47: .403, 52: .411}
rows = []
for k, nm in (('1', '1st'), ('2', '2nd'), ('3', '3rd'), ('R', 'Rev')):
    g = gears[k]; wt = TS / (g['driver'] / 2 / 1000)
    weak = min(g['driver'], g['driven']); b = 5.0 if weak == g['driver'] else 6.0
    sig = wt / (b * 1.0 * YL[weak]); kf = 1.4 if k == 'R' else 1.0
    rows.append(dict(gear=nm, pair=f"{g['driver']}:{g['driven']}", wt=wt, weak=weak, b=b, Y=YL[weak], sigma=sig * kf, sf=28.1 / (sig * kf)))
res['lewis'] = rows
T_ax = TS * RAT[0] * ETA1
res['dog'] = dict(T=T_ax, F=T_ax / 0.0087, bearing=T_ax / 0.0087 / 2 / (3.0 * 3.0), shear=T_ax / 0.0087 / 2 / (6.07 * 3.0))
# 2026-09-30 audit: rear axle. The wheels overhang the bearings, so the Ø5.35 double-D wheel seat (3.6 across flats) governs.
def _dd_zmin(d=5.35, f=3.6, n=400):
    r = d / 2; h = d / n; pts = []
    for i in range(n):
        for j in range(n):
            x = -r + (i + .5) * h; y = -r + (j + .5) * h
            if x * x + y * y <= r * r and abs(y) <= f / 2: pts.append((x, y))
    best = 1e9
    for k in range(0, 180, 5):
        c, s_ = math.cos(math.radians(k)), math.sin(math.radians(k))
        u = [x * s_ - y * c for x, y in pts]
        I = sum(v * v for v in u) * h * h; best = min(best, I / max(abs(v) for v in u))
    return best
ARM = P['wheel_y']['hub_face'] - (P['wheel_y']['tire_in'] + P['wheel_y']['tire_out']) / 2      # seat root to tyre mid-plane (mm)
Z_SEAT = _dd_zmin(); SY_AL = 240.0                                                              # mm^3; 6061-T6 minimum yield (MPa)
_n = (M_CAR + 1.0) * G * math.cos(th) * res['ramp']['rear_share'] / 2; _t = F1 / 2              # per rear tyre on the ramp (N)
_sb = math.hypot(_n, _t) * ARM / Z_SEAT; _tau = _t * RW * 1000 / (2 * Z_SEAT)
res['axle'] = dict(arm=ARM, z=Z_SEAT, ramp=math.sqrt(_sb ** 2 + 3 * _tau ** 2), f_yield=SY_AL * Z_SEAT / ARM,
                   skid=P['L']['z_skid'] + KIT['tire_od'] / 2)                                  # skid rail height above ground (mm)
# 2026-09-30 audit: speed margins (volts at the motor terminals; the 7.2 V pack loses about 1.5 V in the L298N)
def _bisect(fn, lo, hi):
    for _ in range(40):
        mid = (lo + hi) / 2
        if fn(mid) >= 1.25: hi = mid
        else: lo = mid
    return (lo + hi) / 2
res['speed_margin'] = dict(v_57=sim(RAT, start=START, volt=5.7 / 6)['v_avg'],
                           volt_min=6 * _bisect(lambda u: sim(RAT, start=START, volt=u)['v_avg'], 0.9, 1.0),
                           drag_max=-_bisect(lambda f: sim(RAT, start=START, Fres=-f)['v_avg'], -0.25, -0.16))
if __name__ == '__main__':
    import json
    print({k: (round(v['v_avg'], 3), round(v['t'], 2), v['shifts']) for k, v in res['scen'].items()})
    print('start in 1st:', round(res['start1']['v_avg'], 3))
    print('vtop', [round(x, 2) for x in res['vtop']], 'vnl', [round(x, 2) for x in res['vnl']], 'Fstall', [round(x, 2) for x in res['fstall']])
    print('ramp', {k: round(v, 3) for k, v in res['ramp'].items()})
    print('agility', {k: round(v, 2) for k, v in res['agility'].items()})
    for r in res['lewis']: print({k: (round(v, 2) if isinstance(v, float) else v) for k, v in r.items()})
    print('dog', {k: round(v, 3) for k, v in res['dog'].items()})
    for ff in SENS_F: print(ff, [round(res['sens'][(vv, ff)], 3) for vv in (5.4, 6.0, 6.6, 7.2)])

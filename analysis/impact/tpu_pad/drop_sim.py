"""1 kg (or 3 kg) dropped 250 mm on cap + pad + holder + deck + car on its wheels. Lumped masses, explicit integration, 2026-11-04. Units N, mm, kg, s (forces scaled).

weight -> contact -> cap (0.026 kg) -> pad curve -> holder node (0.02 kg) -> holder/deck spring k_h -> car (0.6 kg at the roof) -> ground.
Car to ground at the roof point X 45 of the 125 mm wheelbase: sink = 0.64 y_rear + 0.36 y_front, rear share 0.64 F, front 0.36 F. Rear: two tyres k_r each, then the foot (T16 v10)
after a 3 mm gap. Front: two Sharingon wheels k_f each, then the wheel seat limit of 2 x 112 N is only reported. Pad curve: rib_beam, plastic hinges, rate factor applied to force;
unloads along its initial slope. Rib contact not modelled: curve held at its value after the first drop-off past 4.5 mm then stiffened. Screening only.
"""
import numpy as np
from rib_beam import run

G = 9810.0                                                 # mm/s2


def curve(a, t0, t1, kind='S', sy=3.73 / 0.25, L=327.0, rate=1.0, H=8.3):
    r = run(a=a, t0=t0, t1=t1, kind=kind, s_y=sy, dd=0.05, dmax=4.5, H=H)
    x = np.concatenate(([0.0], r[:, 0], [5.0, 6.0, 7.0, 7.5]))
    Fend = r[-1, 1] * L * rate
    F = np.concatenate(([0.0], r[:, 1] * L * rate, [Fend + 150.0, Fend + 1500.0, Fend + 9000.0, Fend + 30000.0]))     # rib contact, then bottoming: assumed
    return x, F


def sim(x_c, F_c, m=1.0, k_h=722.0, k_r=50.0, k_f=200.0, gap=3.0, k_foot=1500.0, h=250.0):
    v0 = (2 * G * h)**0.5
    k_un = np.max(np.gradient(F_c, x_c))
    M = np.array([m, 0.026, 0.02, 0.6])
    y = np.zeros(4); v = np.array([v0, 0.0, 0.0, 0.0])      # + down, weight just touching
    dt = 2e-7 * 5
    xmax = Fmax_seen = 0.0
    out = dict(F_pad=0.0, F_holder=0.0, F_ground=0.0, x_pad=0.0, y_car=0.0, y_rear=0.0, y_front=0.0, F_rear_tyre=0.0, F_front_wheel=0.0)
    Fp_at_max = 0.0
    t = 0.0; v_rebound = None
    while t < 0.04:
        # contact weight on cap: stiff, no tension
        Fc = max(0.0, 8000.0 * (y[0] - y[1]))
        x = y[1] - y[2]
        if x >= xmax:
            xmax = max(x, 0.0)
            Fp = float(np.interp(xmax, x_c, F_c))
            Fp_at_max = Fp
        else:
            Fp = max(0.0, Fp_at_max - k_un * (xmax - x))
        Fh = max(0.0, k_h * (y[2] - y[3]))
        # ground force at the roof point for sink y[3]: solve by a fixed-point on F
        yc = max(y[3], 0.0)
        F_low, F_high = 0.0, 20000.0
        for _ in range(26):
            Fg = 0.5 * (F_low + F_high)
            Fr = 0.64 * Fg; Ff = 0.36 * Fg
            yr = Fr / (2 * k_r) if Fr / (2 * k_r) < gap else gap + (Fr - 2 * k_r * gap) / (2 * k_r + 2 * k_foot)
            yf = Ff / (2 * k_f)
            if 0.64 * yr + 0.36 * yf < yc:
                F_low = Fg
            else:
                F_high = Fg
        A = 1000.0 * np.array([-Fc, Fc - Fp, Fp - Fh, Fh - Fg]) / M + G     # N / kg = 1000 mm/s2
        v = v + A * dt; y = y + v * dt; t += dt
        out['F_pad'] = max(out['F_pad'], Fp); out['F_holder'] = max(out['F_holder'], Fh); out['F_ground'] = max(out['F_ground'], Fg)
        out['x_pad'] = max(out['x_pad'], xmax); out['y_car'] = max(out['y_car'], y[3])
        if out['F_ground'] == Fg:
            out['y_rear'] = yr; out['y_front'] = yf; out['F_rear_tyre'] = Fr / 2; out['F_front_wheel'] = Ff / 2
        if Fc == 0.0 and t > 0.002 and v_rebound is None and v[0] < 0:
            v_rebound = -v[0]
            break
    out['rebound_mm'] = (v_rebound**2 / (2 * G)) if v_rebound else None
    return out


if __name__ == '__main__':
    print('name, then for rate 1.0 / 1.3: holder force N, pad crush mm, car sink mm, rebound mm')
    designs = [('B01 as drawn, hinge 2.8 t2', dict(a=.6, t0=.65, t1=.85, sy=11.2), 327.0), ('B01 as drawn, hinge 3.73 t2', dict(a=.6, t0=.65, t1=.85), 327.0), ('B01 as drawn, hinge 5.6 t2', dict(a=.6, t0=.65, t1=.85, sy=22.4), 327.0),
               ('S a1.0 p5.5 t.65-.85', dict(a=1.0, t0=.65, t1=.85), 327.0), ('S a1.4 p6.5 t.65-.85', dict(a=1.4, t0=.65, t1=.85), 277.0), ('S a1.4 p6.5 t.55-.75', dict(a=1.4, t0=.55, t1=.75), 277.0), ('S a1.8 p7.5 t.65-.85', dict(a=1.8, t0=.65, t1=.85), 240.0), ('S a1.8 p7.5 t.80-1.0', dict(a=1.8, t0=.8, t1=1.0), 240.0)]
    for name, kw, L in designs:
        row = []
        for rate in (1.0, 1.3):
            x, F = curve(L=L, rate=rate, **kw)
            o = sim(x, F)
            row.append('%5.0f %4.1f %4.1f %4.0f' % (o['F_holder'], o['x_pad'], o['y_car'], o['rebound_mm'] or -1))
        print('%-30s %s  | %s  front %3.0f rear %3.0f N' % (name, row[0], row[1], o['F_front_wheel'], o['F_rear_tyre']), flush=True)

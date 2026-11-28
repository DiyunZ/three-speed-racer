import math, itertools, json

# ---- motor (Adafruit 3777 TT, 6 V datasheet point) ----
W0 = 250 * 2 * math.pi / 60      # rad/s no-load at output shaft
TS = 0.0785                      # N*m stall
R  = 0.0335                      # m loaded rolling radius (tyre OD 67.2 measured)
G0 = 9.81
J_OUT = 2.0e-4                   # kg*m^2 rotor inertia reflected to TT output (estimate)

def sim_speed(G, m=0.65, Fres=0.25, eta=0.88, dist=8.0, t_shift=0.35, start=0, volt=1.0, verbose=False):
    """G: list of forward ratios (motor-out rev / wheel rev), low->high gear. returns (time, v_end, log)"""
    w0, ts = W0 * volt, TS * volt
    g = start; v = 0.0; x = 0.0; t = 0.0; dt = 0.001
    log = []
    shifting = 0.0
    while x < dist and t < 60:
        if shifting > 0:
            a = -Fres / m if v > 0 else 0.0
            shifting -= dt
        else:
            Gi = G[g]
            wm = Gi * v / R
            Tm = max(0.0, ts * (1 - wm / w0))
            F = eta * Gi * Tm / R
            meq = m + J_OUT * Gi**2 / R**2
            a = (F - Fres) / meq
            # upshift rule: next gear gives more net force at this speed
            if g + 1 < len(G):
                Gn = G[g + 1]
                Fn = eta * Gn * max(0.0, ts * (1 - Gn * v / R / w0)) / R
                if Fn >= F:
                    g += 1; shifting = t_shift
                    log.append((round(t, 2), round(x, 2), round(v, 3), g + 1))
        v = max(0.0, v + a * dt); x += v * dt; t += dt
    return t, v, log

def vtop(Gi, Fres=0.25, eta=0.88, volt=1.0):
    k = Fres * R / (eta * TS * volt)
    return max(0.0, (R * W0 * volt / Gi) * (1 - k / Gi))

S = 65  # tooth sum (module 1 -> centre distance 32.5)
first = (13, 52)
G1 = first[1] / first[0]
cands2 = [(a, S - a) for a in range(24, 40)]     # driver, driven
cands3 = [(a, S - a) for a in range(40, 50)]
rows = []
for d2, d3 in itertools.product(cands2, cands3):
    G2 = d2[1] / d2[0]; G3 = d3[1] / d3[0]
    res = {}
    for F in (0.20, 0.25, 0.30, 0.35):
        t, vend, _ = sim_speed([G1, G2, G3], Fres=F)
        res[F] = 8.0 / t
    rows.append((d2, d3, G2, G3, res))
rows.sort(key=lambda r: -(r[4][0.25] + r[4][0.30]))
print('best (2nd, 3rd) pairs by avg speed over 8 m [start in 1st = 13:52, m=0.65 kg, eta=0.88, 6 V]')
print(' 2nd      3rd      G2     G3    vavg@0.20  @0.25  @0.30  @0.35 N')
for d2, d3, G2, G3, res in rows[:12]:
    print(f' {d2[0]}:{d2[1]:<4d}  {d3[0]}:{d3[1]:<4d}  {G2:5.3f}  {G3:5.3f}   ' + '  '.join(f'{res[F]:5.3f}' for F in (0.20, 0.25, 0.30, 0.35)))
print()
for name, G in (('geometric 29:36 / 47:18', [G1, 36/29, 18/47]),):
    for F in (0.25,):
        t, vend, log = sim_speed(G, Fres=F)
        print(name, 'F=', F, 't=', round(t, 2), 'vavg=', round(8/t, 3), 'vend=', round(vend, 3), log)

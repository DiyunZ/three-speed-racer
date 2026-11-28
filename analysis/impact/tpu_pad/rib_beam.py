"""Force against crush of one rib of TPU_pad_B01, large deflection, per mm of rib length (2026-11-04). Units N, mm, MPa.

Planar beam chain, ends clamped to the skins (top end moved down, no sideways movement). Bending law M = Mp tanh(E I k / Mp): elastic, then a plastic
hinge at Mp = c s t^2, for monotonic loading only. Bambu TPU for AMS, printed with the top down, so the rib bends across its layers:
E_Z 600 MPa, tensile strength Z 11.2 MPa, elongation at break Z 31 % (datasheet V1.0, annealed specimens). No test of this material in compression or at impact rate exists here.
No contact between ribs. The result is a screening estimate, to be replaced by a measured curve.
"""
import math
import numpy as np


def shape(H, a, kind, n):
    u = np.linspace(0.0, 1.0, n)
    z = H * (1 - u)                                        # top to bottom
    if kind == 'S':
        x = a * np.sin(2 * math.pi * u)
    else:                                                  # 'C': one bow, tangent to the skins at both ends
        x = a * 0.5 * (1 - np.cos(2 * math.pi * u))
    return x, z, u


def thickness(u, H, t0, t1, R):
    t = t0 + (t1 - t0) * u
    d = np.minimum(u, 1 - u) * H
    add = np.where(d < R, 2 * (R - np.sqrt(np.maximum(R**2 - (R - d)**2, 0.0))), 0.0)   # root fillet both sides
    return t + np.minimum(add, 2.0), t


def energy_grad(q, p, l0, EA, EI, Mp, k0):
    """q: free x, z of interior nodes; p: all nodes (filled in place)."""
    n = p.shape[0]
    p[2:n - 2] = q.reshape(-1, 2)
    d = p[1:] - p[:-1]
    l = np.hypot(d[:, 0], d[:, 1])
    ang = np.arctan2(d[:, 1], d[:, 0])
    da = np.angle(np.exp(1j * (ang[1:] - ang[:-1])))       # angle between neighbouring segments
    lm = 0.5 * (l0[1:] + l0[:-1])
    k = da / lm - k0
    s = (l - l0) / l0
    Es = 0.5 * EA * s**2 * l0
    r = EI[1:-1] * k / Mp[1:-1]
    Eb = (Mp[1:-1]**2 / EI[1:-1]) * np.log(np.cosh(np.clip(r, -300, 300))) * lm
    M = Mp[1:-1] * np.tanh(r)                              # moment at interior nodes
    g = np.zeros_like(p)
    f = (EA * s / l)[:, None] * d
    g[1:] += f; g[:-1] -= f
    # d(ang)/dp for a segment from a to b: (-dy, dx) / l^2 on b, opposite on a
    dang = np.stack([-d[:, 1], d[:, 0]], axis=1) / (l**2)[:, None]
    # da_i = ang[i+1] - ang[i], force conjugate is M_i
    for sgn, seg, Mi in ((1.0, np.arange(1, n - 1), M), (-1.0, np.arange(0, n - 2), M)):
        v = sgn * (Mi[:, None]) * dang[seg]
        np.add.at(g, seg + 1, v)
        np.add.at(g, seg, -v)
    return Es.sum() + Eb.sum(), g, k


def run(H=8.3, a=0.6, kind='S', t0=0.65, t1=0.85, R=0.8, E=600.0 / (1 - 0.45**2), s_y=11.2, c=0.25, dmax=7.0, dd=0.05, n=49, verbose=False):
    x, z, u = shape(H, a, kind, n)
    p = np.stack([x, z], axis=1)
    p0 = p.copy()
    d0 = p[1:] - p[:-1]
    l0 = np.hypot(d0[:, 0], d0[:, 1])
    ang0 = np.arctan2(d0[:, 1], d0[:, 0])
    lm0 = 0.5 * (l0[1:] + l0[:-1])
    k0 = np.angle(np.exp(1j * (ang0[1:] - ang0[:-1]))) / lm0
    t_eff, t_nom = thickness(u, H, t0, t1, R)
    I = t_eff**3 / 12.0
    EI = E * I
    Mp = c * s_y * t_eff**2
    tseg = 0.5 * (t_eff[1:] + t_eff[:-1])
    EA = E * tseg
    res = []
    free = np.arange(2, n - 2)
    q = p[free].ravel().copy()
    delta = 0.0
    while delta < dmax - 1e-9:
        delta += dd
        p[0] = p0[0] + (0.0, -delta)
        p[1] = p0[1] + (0.0, -delta)
        for it in range(60):
            e, g, k = energy_grad(q, p, l0, EA, EI, Mp, k0)
            r = g[free].ravel()
            if np.abs(r).max() < 1e-5:
                break
            m = q.size
            H_ = np.zeros((m, m)); h = 1e-6
            bw = 11                                        # a node couples to nodes +-2, so DOF +-5: colours 11 apart do not overlap
            for c_ in range(bw):
                dq = np.zeros(m); idx = np.arange(c_, m, bw); dq[idx] = h
                _, g2, _ = energy_grad(q + dq, p.copy(), l0, EA, EI, Mp, k0)
                col = (g2[free].ravel() - r) / h
                for j in idx:
                    lo, hi = max(0, j - 5), min(m, j + 6)
                    H_[lo:hi, j] = col[lo:hi]
            H_ = 0.5 * (H_ + H_.T)
            w, V = np.linalg.eigh(H_)                      # past buckling the Hessian is indefinite: step along |eigenvalues|
            w = np.maximum(np.abs(w), 1e-3 * np.abs(w).max() * 1e-3 + 1e-9)
            st = -(V @ ((V.T @ r) / w))
            al = 1.0
            e0 = e
            sl = float(r @ st)
            for _ in range(20):
                en, _, _ = energy_grad(q + al * st, p.copy(), l0, EA, EI, Mp, k0)
                if en <= e0 + 1e-4 * al * sl:
                    break
                al *= 0.5
            q = q + al * st
        e, g, k = energy_grad(q, p, l0, EA, EI, Mp, k0)
        P = g[:2, 1].sum()                                 # dE/dz on the top two nodes: positive when the rib pushes back
        eps = np.abs(k) * t_nom[1:-1] / 2.0                 # fibre strain from the curvature change, nominal wall
        lm_ = 0.5 * (l0[1:] + l0[:-1])
        w_ = max(int(round(0.75 / lm_.mean())), 1)          # rotation over about one wall thickness: a hinge's fibre strain is about half of it
        th = np.convolve(np.abs(k) * lm_, np.ones(w_), mode='same').max()
        res.append((delta, abs(P), eps.max(), p[:, 0].max(), p[:, 0].min(), e, th))
    return np.array(res)


if __name__ == '__main__':
    import json, sys, time
    t = time.time()
    # gradient check
    x, z, u = shape(8.3, 0.6, 'S', 21)
    p = np.stack([x, z], axis=1); d0 = p[1:] - p[:-1]; l0 = np.hypot(d0[:, 0], d0[:, 1])
    a0 = np.arctan2(d0[:, 1], d0[:, 0]); k0 = np.angle(np.exp(1j * (a0[1:] - a0[:-1]))) / (0.5 * (l0[1:] + l0[:-1]))
    te, tn = thickness(u, 8.3, .65, .85, .8)
    pp = p + 0.05 * np.random.default_rng(1).normal(size=p.shape)
    q0 = pp[2:-2].ravel().copy(); EIg = 750 * te**3 / 12; Mpg = .25 * 11.2 * te**2; EAg = 750 * .5 * (te[1:] + te[:-1])
    e0, g0, _ = energy_grad(q0, pp.copy(), l0, EAg, EIg, Mpg, k0)
    num = []
    for i in range(q0.size):
        dq = np.zeros(q0.size); dq[i] = 1e-6
        num.append((energy_grad(q0 + dq, pp.copy(), l0, EAg, EIg, Mpg, k0)[0] - energy_grad(q0 - dq, pp.copy(), l0, EAg, EIg, Mpg, k0)[0]) / 2e-6)
    print('gradient check, largest error', float(np.abs(np.array(num) - g0[2:-2].ravel()).max()))
    for s_y, lab in ((11.2, 'hinge 0.25 x 11.2 MPa'), (22.4, 'hinge 0.25 x 22.4 MPa')):
        r = run(s_y=s_y)
        print(lab, '%.1f s' % (time.time() - t))
        print('  crush  force N/mm  strain  x range  energy N.mm/mm')
        for row in r[9::10]:
            print('  %5.2f  %8.3f  %6.3f  %5.2f %5.2f  %8.2f  %5.2f' % tuple(row))

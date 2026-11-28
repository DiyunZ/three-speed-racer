"""2-D topology optimisation of the side-plate windows (plane stress, 3 mm PLA).
SIMP (p = 3), density filter + Heaviside projection with continuation, OC update, compliance of two load cases:
  LC1  drop, skids touch: 3 beam-strip patches on the top edge (966 N), rear skid + front roller pin supports
  LC2  drop before touch-down: same top load, rear support at the axle bore instead of the skid (weight 0.3)
Passive solid: outline rim, bosses/screw lands/slot margins (styling.keepouts of both plates), top-edge band; passive void: holes, slots, ports.
Usage: python topo.py AREA_mm2  -> topo_<area>.npz + .png"""
import json, math, os, sys, time
import numpy as np
import scipy.sparse as sp
from scipy.sparse.linalg import splu
from matplotlib.path import Path
import matplotlib; matplotlib.use('Agg')
import matplotlib.pyplot as plt
from shapely.geometry import Point
from shapely import contains_xy
import plategeom as G

HERE = os.path.dirname(os.path.abspath(__file__))
H = 0.75; X0, Y0 = -46.0, -30.6; NX, NY = 252, 108
NU, T = 0.36, 3.0
F_PLATE = 966.0
PATCHES = [(19.0, 33.0), (37.0, 51.0), (55.0, 69.0)]
REAR_FIXED = True


def ke_q4(nu):
    """Unit-modulus plane-stress Q4 stiffness, square element (size-independent), nodes BL, BR, TR, TL."""
    D = 1 / (1 - nu**2) * np.array([[1, nu, 0], [nu, 1, 0], [0, 0, (1 - nu) / 2]])
    K = np.zeros((8, 8)); g = 1 / math.sqrt(3)
    xy = np.array([[-1, -1], [1, -1], [1, 1], [-1, 1]], float)
    for xi in (-g, g):
        for eta in (-g, g):
            dN = 0.25 * np.array([[-(1 - eta), (1 - eta), (1 + eta), -(1 + eta)], [-(1 - xi), -(1 + xi), (1 + xi), (1 - xi)]])
            J = dN @ xy; dNx = np.linalg.solve(J, dN)
            B = np.zeros((3, 8)); B[0, 0::2] = dNx[0]; B[1, 1::2] = dNx[1]; B[2, 0::2] = dNx[1]; B[2, 1::2] = dNx[0]
            K += B.T @ D @ B * np.linalg.det(J)
    return K


def setup():
    ex = X0 + (np.arange(NX) + 0.5) * H; ey = Y0 + (np.arange(NY) + 0.5) * H
    EX, EY = np.meshgrid(ex, ey, indexing='ij')                      # (NX, NY), element e = i*NY + j
    cx, cy = EX.ravel(), EY.ravel()
    out = G.outline(); hol = G.holes('L'); keep = G.keep_solid()
    inside = contains_xy(out, cx, cy)
    void = ~inside | contains_xy(hol, cx, cy)
    rim = inside & ~contains_xy(out.buffer(-3.5), cx, cy)
    top = inside & (cy > 50.0 - 4.0)
    solid = ~void & (contains_xy(keep, cx, cy) | rim | top)
    if REAR_FIXED:                                                   # behind the axle: Rev G as built (windows U0/U1/L1 and their webs)
        rear_w = G.revG_windows('L', names=('U0', 'L1'))
        void |= inside & contains_xy(rear_w, cx, cy)
        solid |= inside & ~void & (cx < -13.0)
    return cx, cy, void, solid


def run(area_target, maxit=260, rmin=3.0, w2=0.3, tag=None):
    t0 = time.time()
    cx, cy, void, solid = setup()
    ne = NX * NY; nn = (NX + 1) * (NY + 1); ndof = 2 * nn
    i, j = np.divmod(np.arange(ne), NY)
    n1 = i * (NY + 1) + j; n2 = (i + 1) * (NY + 1) + j; n3 = n2 + 1; n4 = n1 + 1
    edof = np.stack([2 * n1, 2 * n1 + 1, 2 * n2, 2 * n2 + 1, 2 * n3, 2 * n3 + 1, 2 * n4, 2 * n4 + 1], axis=1)
    KE = ke_q4(NU)
    iK = np.kron(edof, np.ones((8, 1), int)).ravel(); jK = np.kron(edof, np.ones((1, 8), int)).ravel()
    nxp = X0 + np.repeat(np.arange(NX + 1), NY + 1) * H; nyp = Y0 + np.tile(np.arange(NY + 1), NX + 1) * H
    # supports / loads
    top_nodes = lambda a, b: np.where((np.abs(nyp - 49.65) < 1e-6) & (nxp > a) & (nxp < b))[0]
    F1 = np.zeros(ndof)
    for a, b in PATCHES:
        nd = top_nodes(a, b); F1[2 * nd + 1] -= F_PLATE / 3 / len(nd)
    skid = np.where((np.abs(nyp - Y0) < 1e-6) & (nxp > -4) & (nxp < 11))[0]
    roller = np.where((np.hypot(nxp - 125, nyp + 18.6) < 2.6) & (nyp < -18.6))[0]
    axle = np.where((np.hypot(nxp, nyp) < 7.6) & (np.hypot(nxp, nyp) > 6.0) & (nyp > 0))[0]
    fix1 = np.unique(np.concatenate([2 * skid + 1, 2 * roller + 1, [2 * skid[len(skid) // 2]]]))
    fix2 = np.unique(np.concatenate([2 * axle + 1, 2 * roller + 1, [2 * axle[len(axle) // 2]]]))
    free1 = np.setdiff1d(np.arange(ndof), fix1); free2 = np.setdiff1d(np.arange(ndof), fix2)
    # density filter
    r = int(math.ceil(rmin / H)); rows, cols, vals = [], [], []
    for di in range(-r + 1, r):
        for dj in range(-r + 1, r):
            w = rmin / H - math.hypot(di, dj)
            if w <= 0: continue
            ii, jj = i + di, j + dj; ok = (ii >= 0) & (ii < NX) & (jj >= 0) & (jj < NY)
            rows.append(np.arange(ne)[ok]); cols.append((ii * NY + jj)[ok]); vals.append(np.full(ok.sum(), w))
    Hf = sp.csr_matrix((np.concatenate(vals), (np.concatenate(rows), np.concatenate(cols))), shape=(ne, ne))
    Hs = np.asarray(Hf.sum(axis=1)).ravel()
    design = ~void & ~solid
    A_fixed = solid.sum() * H * H
    vf = (area_target - A_fixed) / (design.sum() * H * H)
    x = np.where(design, vf, 0.0); x[solid] = 1.0
    beta, eta = 1.0, 0.5
    Emin, p = 1e-6, 3.0
    hist = []
    for it in range(maxit):
        xt = (Hf @ x) / Hs
        xp = (np.tanh(beta * eta) + np.tanh(beta * (xt - eta))) / (np.tanh(beta * eta) + np.tanh(beta * (1 - eta)))
        xp[void] = 0.0; xp[solid] = 1.0
        E = Emin + xp**p * (1 - Emin)
        K = sp.csr_matrix((np.outer(E, KE.ravel()).ravel() * T, (iK, jK)), shape=(ndof, ndof))
        c, dc = 0.0, np.zeros(ne)
        for F, free, w in ((F1, free1, 1.0), (F1, free2, w2)):
            U = np.zeros(ndof); lu = splu(K[free][:, free].tocsc()); U[free] = lu.solve(F[free])
            ue = U[edof]; ce = np.einsum('ij,jk,ik->i', ue, KE, ue) * T
            c += w * float(E @ ce); dc += -w * p * xp**(p - 1) * (1 - Emin) * ce
        dxp = beta * (1 - np.tanh(beta * (xt - eta))**2) / (np.tanh(beta * eta) + np.tanh(beta * (1 - eta)))
        dc = Hf.T @ (dc * dxp / Hs); dv = Hf.T @ (dxp / Hs)
        dc[~design] = 0.0; dv[~design] = 1e-9
        l1, l2, move = 0.0, 1e9, 0.1
        while (l2 - l1) / (l1 + l2 + 1e-30) > 1e-4:
            lm = 0.5 * (l1 + l2)
            xn = np.clip(x * np.sqrt(np.maximum(-dc, 0) / (dv * lm)), np.maximum(0, x - move), np.minimum(1, x + move))
            xn[~design] = x[~design]
            xtn = (Hf @ xn) / Hs
            xpn = (np.tanh(beta * eta) + np.tanh(beta * (xtn - eta))) / (np.tanh(beta * eta) + np.tanh(beta * (1 - eta)))
            xpn[void] = 0; xpn[solid] = 1
            if xpn.sum() * H * H > area_target: l1 = lm
            else: l2 = lm
        change = np.abs(xn - x).max(); x = xn
        hist.append((it, c, float(xp.sum() * H * H), beta, change))
        if it % 20 == 0: print('it %3d c %.4g area %.0f beta %g change %.3f  %.0fs' % (it, c, xp.sum() * H * H, beta, change, time.time() - t0), flush=True)
        if (it > 30 and it % 30 == 0) and beta < 16: beta *= 2
    xp_final = xp
    tag = tag or 'topoS_%d' % area_target
    np.savez_compressed(os.path.join(HERE, tag + '.npz'), xp=xp_final.reshape(NX, NY), void=void.reshape(NX, NY), solid=solid.reshape(NX, NY),
                        X0=X0, Y0=Y0, H=H, hist=np.array(hist))
    fig, ax = plt.subplots(figsize=(10, 4.6), dpi=160)
    ax.imshow(np.where(void.reshape(NX, NY), np.nan, xp_final.reshape(NX, NY)).T, origin='lower', cmap='Greys', vmin=0, vmax=1,
              extent=(X0, X0 + NX * H, Y0, Y0 + NY * H))
    ax.set_aspect('equal'); ax.set_title('%s: target %d mm², compliance %.4g' % (tag, area_target, hist[-1][1])); fig.tight_layout()
    fig.savefig(os.path.join(HERE, tag + '.png')); plt.close(fig)
    print('done', tag, 'final c %.4g area %.0f in %.0fs' % (hist[-1][1], xp_final.sum() * H * H, time.time() - t0))
    return hist[-1]


if __name__ == '__main__':
    run(float(sys.argv[1]))

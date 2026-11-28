"""Printed-mass estimate that mimics a slicer: voxelise the part (0.1 mm in XY, 0.2 mm layers), then count as solid every voxel within
`walls` x 0.4 mm of the layer outline (perimeters) or within `skins` layers of a top/bottom surface; the rest is infill at `infill`.
Calibrated against the build sheet's Cura weight of P16 (Rev G side plate: 3 walls, 4 top/bottom, 20 % grid -> 24.7 g).
occ_from_cad(path): ray-cast columns through the surface triangulation of a STEP/BREP (gmsh); occ_from_layers(): extruded shapely faces."""
import math, sys, json, os
import numpy as np
from scipy import ndimage

RHO = 1.24
OFF = 0.0137                                   # grid offset so that columns never hit CAD edges exactly


def occ_from_cad(path, h=0.1, dz=0.2):
    import gmsh
    gmsh.initialize(); gmsh.option.setNumber('General.Terminal', 0)
    gmsh.model.add('pm'); gmsh.merge(path); gmsh.model.occ.synchronize() if hasattr(gmsh.model, 'occ') else None
    gmsh.option.setNumber('Mesh.MeshSizeMax', 0.6); gmsh.option.setNumber('Mesh.MeshSizeMin', 0.05)
    gmsh.option.setNumber('Mesh.MeshSizeFromCurvature', 24)
    gmsh.model.mesh.generate(2)
    tags, xyz, _ = gmsh.model.mesh.getNodes(); P = xyz.reshape(-1, 3); idx = {t: i for i, t in enumerate(tags)}
    et, _, en = gmsh.model.mesh.getElements(2)
    tri = np.array([idx[t] for t in en[list(et).index(2)]]).reshape(-1, 3)
    vol = sum(gmsh.model.occ.getMass(3, t) for _, t in gmsh.model.getEntities(3)) / 1000 if gmsh.model.getEntities(3) else None
    gmsh.finalize()
    lo, hi = P.min(axis=0), P.max(axis=0)
    xs = np.arange(lo[0] + OFF, hi[0], h); ys = np.arange(lo[1] + OFF, hi[1], h)
    zs = np.arange(lo[2] + dz / 2, hi[2], dz)
    nx, ny = len(xs), len(ys)
    hits = [[] for _ in range(nx * ny)]
    A, B, C = P[tri[:, 0]], P[tri[:, 1]], P[tri[:, 2]]
    for a, b, c in zip(A, B, C):
        d = (b[0] - a[0]) * (c[1] - a[1]) - (c[0] - a[0]) * (b[1] - a[1])
        if abs(d) < 1e-12: continue                                       # vertical triangle
        x0, x1 = min(a[0], b[0], c[0]), max(a[0], b[0], c[0]); y0, y1 = min(a[1], b[1], c[1]), max(a[1], b[1], c[1])
        i0, i1 = np.searchsorted(xs, x0), np.searchsorted(xs, x1); j0, j1 = np.searchsorted(ys, y0), np.searchsorted(ys, y1)
        if i1 <= i0 or j1 <= j0: continue
        X, Y = np.meshgrid(xs[i0:i1], ys[j0:j1], indexing='ij')
        l1 = ((b[0] - X) * (c[1] - Y) - (c[0] - X) * (b[1] - Y)) / d
        l2 = ((c[0] - X) * (a[1] - Y) - (a[0] - X) * (c[1] - Y)) / d
        l3 = 1 - l1 - l2
        ins = (l1 >= 0) & (l2 >= 0) & (l3 >= 0)
        if not ins.any(): continue
        Z = l1 * a[2] + l2 * b[2] + l3 * c[2]
        ii, jj = np.nonzero(ins)
        for i, j, z in zip(ii + i0, jj + j0, Z[ins]): hits[i * ny + j].append(z)
    occ = np.zeros((len(zs), nx, ny), bool)
    for k, hz in enumerate(hits):
        if len(hz) < 2: continue
        hz = np.sort(hz)
        if len(hz) % 2: hz = hz[:-1]
        i, j = divmod(k, ny)
        for z0, z1 in zip(hz[0::2], hz[1::2]):
            occ[(zs > z0) & (zs < z1), i, j] = True
    return occ, h, dz, vol


def occ_from_layers(parts, h=0.1, dz=0.2):
    """parts: list of (z0, z1, shapely geometry) extruded between z0 and z1."""
    from shapely import contains_xy
    from shapely.ops import unary_union
    allg = unary_union([g for _, _, g in parts]); x0, y0, x1, y1 = allg.bounds
    z0 = min(p[0] for p in parts); z1 = max(p[1] for p in parts)
    xs = np.arange(x0 + OFF, x1, h); ys = np.arange(y0 + OFF, y1, h); zs = np.arange(z0 + dz / 2, z1, dz)
    X, Y = np.meshgrid(xs, ys, indexing='ij')
    occ = np.zeros((len(zs), len(xs), len(ys)), bool)
    for a, b, g in parts:
        m = contains_xy(g, X, Y); sel = (zs > a) & (zs < b)
        occ[sel] |= m[None]
    return occ, h, dz


def slicer_mass(occ, h, dz, walls=3, line=0.4, skins=4, infill=0.20):
    nz = occ.shape[0]
    wall = np.zeros_like(occ)
    for k in range(nz):
        if occ[k].any():
            d = ndimage.distance_transform_edt(np.pad(occ[k], 1)) [1:-1, 1:-1] * h
            wall[k] = occ[k] & (d <= walls * line + 1e-9)
    skin = np.zeros_like(occ)
    for s in range(1, skins + 1):
        below = np.zeros_like(occ); below[s:] = occ[:-s]          # voxel s layers below
        above = np.zeros_like(occ); above[:-s] = occ[s:]
        skin |= occ & (~below | ~above)
    solid = occ & (wall | skin)
    v = h * h * dz / 1000                                          # cm3 per voxel
    V, Vs = occ.sum() * v, solid.sum() * v
    return dict(V=V, V_solid=Vs, mass=RHO * (Vs + infill * (V - Vs)), factor=(Vs + infill * (V - Vs)) / V if V else 0)


def p16_layers():
    sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
    import plategeom as G
    from shapely.geometry import Point
    face = G.outline().difference(G.holes('L')).difference(G.revG_windows('L'))
    parts = [(0.0, 3.0, face)]
    for (cx, cy), ro, ri, hb in (((0.0, 0.0), 10.0, 6.525, 2.0), ((32.6, 0.0), 4.5, 1.65, 2.0), ((-19.0, 29.5), 4.0, 1.55, 2.5)):
        parts.append((-hb, 0.0, Point(cx, cy).buffer(ro, 64).difference(Point(cx, cy).buffer(ri, 64))))
    return parts


if __name__ == '__main__':
    out = {}
    occ, h, dz = occ_from_layers(p16_layers())
    r = slicer_mass(occ, h, dz, infill=0.20); out['P16_revG'] = r
    print('P16 rebuilt: V %.2f cm3 (CAD 28.49)  slicer mass %.1f g (Cura 24.7 g)  factor %.3f' % (r['V'], r['mass'], r['factor']), flush=True)
    for name, path in [a.split('=') for a in sys.argv[1:]]:
        occ, h, dz, vol = occ_from_cad(path)
        for fill in (0.20, 0.25):
            r = slicer_mass(occ, h, dz, infill=fill); out[f'{name}_{int(fill * 100)}'] = r
            print('%s: V voxel %.2f (CAD %.2f) cm3, infill %d %% -> %.1f g, factor %.3f' % (name, r['V'], vol or 0, fill * 100, r['mass'], r['factor']), flush=True)
    db = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'printmass.json')
    old = json.load(open(db)) if os.path.exists(db) else {}; old.update(out); json.dump(old, open(db, 'w'), indent=1)

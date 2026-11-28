"""Linear-elastic 3D FEA for the BM4 durability parts (no Fusion Simulation needed).

Pipeline: STEP (exported from the Fusion part) -> gmsh (fuse, tetrahedral mesh) -> scikit-fem, quadratic tetrahedra (P2, 10-node)
-> CG with an algebraic-multigrid preconditioner -> von Mises stress, displacement -> PNG plots + JSON summary.
Boundary regions are picked geometrically on the boundary facets (load face, bearing pads, skids), in mm / N / MPa.

Run (packages in requirements.txt):  python fea.py [validate|beam|plate|all]
"""
import json, math, os, sys, time
import numpy as np
import gmsh
import skfem as fem
from skfem.models.elasticity import linear_elasticity, lame_parameters
from skfem.helpers import dot, sym_grad, trace, eye
import scipy.sparse.linalg as spla
import pyamg
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from mpl_toolkits.mplot3d.art3d import Poly3DCollection

HERE = os.path.dirname(os.path.abspath(__file__))
E, NU, SY = 2760.0, 0.36, 28.1               # PLA, 25 % grid infill (course handout), MPa


# ------------------------------------------------------------------ meshing
def mesh_step(path, h, h_min=None, refine=None, fill=()):
    gmsh.initialize(); gmsh.option.setNumber('General.Terminal', 0)
    gmsh.model.add('m')
    gmsh.model.occ.importShapes(path); gmsh.model.occ.synchronize()
    for (cx, cy, z0, z1, r) in fill:                           # e.g. a pressed-in bearing modelled as a PLA plug
        gmsh.model.occ.addCylinder(cx, cy, z0, 0, 0, z1 - z0, r)
    gmsh.model.occ.synchronize()
    vols = gmsh.model.getEntities(3)
    if len(vols) > 1:
        gmsh.model.occ.fuse([vols[0]], vols[1:]); gmsh.model.occ.synchronize()
    gmsh.option.setNumber('Mesh.MeshSizeMax', h)
    gmsh.option.setNumber('Mesh.MeshSizeMin', h_min or h / 3)
    gmsh.option.setNumber('Mesh.MeshSizeFromCurvature', 12)
    gmsh.option.setNumber('Mesh.Algorithm3D', 10)            # HXT
    gmsh.option.setNumber('Mesh.Optimize', 1)
    if refine:                                                 # (x0, y0, z0, x1, y1, z1, size) boxes
        fields = []
        for (x0, y0, z0, x1, y1, z1, s) in refine:
            f = gmsh.model.mesh.field.add('Box')
            for k, v in (('VIn', s), ('VOut', h), ('XMin', x0), ('YMin', y0), ('ZMin', z0), ('XMax', x1), ('YMax', y1), ('ZMax', z1), ('Thickness', 2.0)):
                gmsh.model.mesh.field.setNumber(f, k, v)
            fields.append(f)
        mf = gmsh.model.mesh.field.add('Min'); gmsh.model.mesh.field.setNumbers(mf, 'FieldsList', fields)
        gmsh.model.mesh.field.setAsBackgroundMesh(mf)
        gmsh.option.setNumber('Mesh.MeshSizeExtendFromBoundary', 0)
    gmsh.model.mesh.generate(3)
    tags, coords, _ = gmsh.model.mesh.getNodes()
    X = coords.reshape(-1, 3)
    idx = {t: i for i, t in enumerate(tags)}
    et, etags, enodes = gmsh.model.mesh.getElements(3)
    tets = np.array([idx[t] for t in enodes[list(et).index(4)]]).reshape(-1, 4)
    gmsh.finalize()
    used = np.unique(tets)                                     # drop orphan nodes (curve/surface-only)
    remap = -np.ones(len(X), dtype=int); remap[used] = np.arange(len(used))
    return fem.MeshTet(X[used].T.copy(), remap[tets].T.copy())


def box_mesh(L, b, d, n):
    """Validation bar 0..L x 0..b x 0..d."""
    m = fem.MeshTet.init_tensor(np.linspace(0, L, n[0] + 1), np.linspace(0, b, n[1] + 1), np.linspace(0, d, n[2] + 1))
    return m


# ------------------------------------------------------------------ solve
def solve(mesh, loads, fixes, label, springs=()):
    """loads: list of (facet_predicate(x,y,z)->bool over facet midpoints, total force vector (Fx,Fy,Fz)) applied as uniform traction.
    fixes: list of (facet_predicate, components tuple e.g. (0,1,2))."""
    t0 = time.time()
    print(label, 'solving...', flush=True)
    e = fem.ElementVector(fem.ElementTetP2())
    ib = fem.Basis(mesh, e, intorder=2)
    lam, mu = lame_parameters(E, NU)
    K = fem.asm(linear_elasticity(lam, mu), ib)
    f = np.zeros(K.shape[0])
    mid = mesh.p[:, mesh.facets].mean(axis=1)                  # facet midpoints (3, nf)
    bf = mesh.boundary_facets()
    spring_rep = []
    for pred, kk in springs:                                   # elastic (Winkler) supports
        sel = bf[pred(*mid[:, bf])]
        fbs = fem.FacetBasis(mesh, e, facets=sel, intorder=3)
        kv = np.array(kk, dtype=float)

        @fem.BilinearForm
        def wink(u, v, w):
            return kv[0] * u[0] * v[0] + kv[1] * u[1] * v[1] + kv[2] * u[2] * v[2]
        K = K + fem.asm(wink, fbs)
        spring_rep.append({'type': 'winkler', 'k_N_per_mm3': list(map(float, kk)), 'facets': int(len(sel))})
    rep = {'label': label, 'nodes': int(mesh.p.shape[1]), 'tets': int(mesh.t.shape[1]), 'dofs': int(K.shape[0]), 'regions': []}
    for pred, F in loads:
        sel = bf[pred(*mid[:, bf])]
        fb = fem.FacetBasis(mesh, e, facets=sel, intorder=3)
        area = fem.asm(fem.Functional(lambda w: 1.0 + 0 * w.x[0]), fem.FacetBasis(mesh, fem.ElementTetP1(), facets=sel))
        tvec = np.array(F, dtype=float) / area

        @fem.LinearForm
        def trac(v, w):
            return tvec[0] * v[0] + tvec[1] * v[1] + tvec[2] * v[2]
        f += fem.asm(trac, fb)
        rep['regions'].append({'type': 'load', 'facets': int(len(sel)), 'area_mm2': float(area), 'F_N': list(map(float, F)), 'pressure_MPa': float(np.linalg.norm(tvec))})
    D = []
    for fx in fixes:
        pred, comps = fx[0], fx[1]
        kind = fx[2] if len(fx) > 2 else 'facet'
        if kind == 'facet':
            sel = bf[pred(*mid[:, bf])]
            dofs = ib.get_dofs(facets=sel)
            for c in comps:
                D.append(dofs.all('u^%d' % (c + 1)))
            a = fem.asm(fem.Functional(lambda w: 1.0 + 0 * w.x[0]), fem.FacetBasis(mesh, fem.ElementTetP1(), facets=sel))
            rep['regions'].append({'type': 'fix', 'components': list(comps), 'facets': int(len(sel)), 'area_mm2': float(a)})
        else:                                                  # line/point support: vertex and edge dofs whose location satisfies pred
            loc = ib.doflocs
            for c in comps:
                ix = np.concatenate([ib.nodal_dofs[c], ib.edge_dofs[c]]) if ib.edge_dofs.size else ib.nodal_dofs[c]
                keep = pred(*loc[:, ix])
                D.append(ix[keep])
            rep['regions'].append({'type': 'line_fix', 'components': list(comps), 'dofs': int(sum(len(d) for d in D[-len(comps):]))})
    D = np.unique(np.concatenate(D)).astype(int) if D else np.array([], dtype=int)
    I = ib.complement_dofs(D)
    A = K[I][:, I].tocsr(); b = f[I]
    # near-null space = 6 rigid-body modes (standard for elasticity AMG)
    loc = ib.doflocs; comp = np.zeros(K.shape[0], dtype=int)
    for c, ix in enumerate(ib.split_indices()): comp[ix] = c
    xc = loc - loc.mean(axis=1, keepdims=True)
    B = np.zeros((K.shape[0], 6))
    for c in range(3): B[comp == c, c] = 1.0
    for k, (a, b_) in enumerate(((0, 1), (1, 2), (2, 0))):     # rotations: u_a = -x_b, u_b = x_a
        B[comp == a, 3 + k] = -xc[b_, comp == a]; B[comp == b_, 3 + k] = xc[a, comp == b_]
    ml = pyamg.smoothed_aggregation_solver(A, B=B[I], max_coarse=2000)
    res = []
    x, info = spla.cg(A, b, M=ml.aspreconditioner(), rtol=1e-9, maxiter=20000, callback=lambda xk: res.append(1))
    u = np.zeros(K.shape[0]); u[I] = x
    rep['cg_iterations'] = len(res); rep['cg_info'] = int(info); rep['regions'] += spring_rep
    # spring reaction check (should balance the applied load)
    rep['spring_reaction_N'] = [float(-(K @ u - f)[ix].sum()) for ix in ib.split_indices()] if springs else None
    # stress at quadrature points
    du = ib.interpolate(u)
    eps = sym_grad(du)
    sig = 2 * mu * eps + lam * trace(eps) * eye(np.ones_like(trace(eps)), 3)
    s = sig
    vm = np.sqrt(0.5 * ((s[0, 0] - s[1, 1])**2 + (s[1, 1] - s[2, 2])**2 + (s[2, 2] - s[0, 0])**2) + 3 * (s[0, 1]**2 + s[1, 2]**2 + s[0, 2]**2))
    vm_el = vm.max(axis=1)                                     # element max over quadrature points
    s1 = np.linalg.eigvalsh(np.moveaxis(s, (0, 1), (-2, -1)))[..., -1].max(axis=1)   # max principal per element
    disp = u[ib.nodal_dofs].T                                  # (nverts, 3)
    rep.update(vm_max=float(vm_el.max()), vm_p999=float(np.percentile(vm_el, 99.9)), vm_p99=float(np.percentile(vm_el, 99)),
               s1_max=float(s1.max()), u_max=float(np.linalg.norm(disp, axis=1).max()),
               FS_vm_max=float(SY / vm_el.max()), FS_vm_p999=float(SY / np.percentile(vm_el, 99.9)), seconds=round(time.time() - t0, 1))
    # reaction check: sum of nodal loads
    rep['applied_load_N'] = [float(f[ix].sum()) for ix in ib.split_indices()]          # P2 partition of unity: sum = resultant
    return u, ib, vm_el, disp, rep


# ------------------------------------------------------------------ plotting
def plot(mesh, vm_el, disp, path, title, view=(25, -60), scale=0.0, vmax=None, zoom=None, aspect=None):
    bf = mesh.boundary_facets()
    tri = mesh.facets[:, bf]                                   # (3, nb)
    owner = mesh.f2t[0, bf]
    val = vm_el[owner]
    P = (mesh.p + scale * disp.T)[:, :]
    polys = np.moveaxis(P[:, tri], 0, -1)                     # (3, nb, 3) -> verts per tri
    polys = np.transpose(P[:, tri], (1, 2, 0))
    vmax = vmax or SY
    cmap = plt.get_cmap('turbo')
    norm = matplotlib.colors.Normalize(vmin=0, vmax=vmax)
    fig = plt.figure(figsize=(7.2, 4.6), dpi=220)
    ax = fig.add_subplot(111, projection='3d')
    pc = Poly3DCollection(polys, facecolors=cmap(norm(val)), edgecolors='none', linewidths=0)
    ax.add_collection3d(pc)
    mn, mx = P.min(axis=1), P.max(axis=1)
    if zoom: mn, mx = np.array(zoom[0]), np.array(zoom[1])
    ax.set_xlim(mn[0], mx[0]); ax.set_ylim(mn[1], mx[1]); ax.set_zlim(mn[2], mx[2])
    ax.set_box_aspect(aspect or (mx - mn))
    ax.view_init(*view); ax.set_axis_off()
    sm = matplotlib.cm.ScalarMappable(cmap=cmap, norm=norm); sm.set_array([])
    cb = fig.colorbar(sm, ax=ax, shrink=0.7, pad=0.02); cb.set_label('von Mises stress (MPa)')
    ax.set_title(title, fontsize=9)
    fig.tight_layout(); fig.savefig(path, dpi=220, bbox_inches='tight'); plt.close(fig)


# ------------------------------------------------------------------ cases
H_BEAM = (1.8, 1.1)    # global / mid-span element size (mm)
Y_SUP = 44.15          # pad centre line |y| (pads |y| 41.65..46.65): span 88.3 mm
F_DESIGN = 1932.0      # N, 3 kg drop, lattice pad eta = 0.65, s = 6 mm (cplus.py)


def validate():
    """Simply supported bar 100 x 10 x 10 (support lines 5 mm from the ends), central line load: compare with Mc/I and PL^3/48EI."""
    L, b, d, P = 110.0, 10.0, 10.0, 200.0
    m = box_mesh(L, b, d, (88, 8, 8))
    near = lambda a, v, tol=1e-6: np.abs(a - v) < tol
    loads = [(lambda x, y, z: (np.abs(z - d) < 0.3) & (np.abs(x - L / 2) < 2.6), (0, 0, -P))]
    fixes = [(lambda x, y, z: near(z, 0) & near(x, 5.0), (0, 1, 2), 'node'), (lambda x, y, z: near(z, 0) & near(x, L - 5.0), (1, 2), 'node')]
    u, ib, vm, disp, rep = solve(m, loads, fixes, 'validation bar')
    Ls = L - 10
    I = b * d**3 / 12
    sig_th = P * (Ls / 4 - 5.0 / 8) * (d / 2) / I               # load spread over c = 5 mm: M = P(L/4 - c/8)
    defl_th = P * Ls**3 / (48 * E * I) + P * Ls / (4 * (5 / 6) * b * d * E / (2 * (1 + NU)))   # bending + shear (Timoshenko)
    mid = np.abs(m.p[0] - L / 2) < 0.7
    rep.update(theory_sigma=sig_th, theory_defl=defl_th, fe_defl_mid=float(-disp[mid, 2].mean()),
               err_defl=float(-disp[mid, 2].mean() / defl_th - 1), err_sigma=float(rep['vm_max'] / sig_th - 1))
    # bending stress at the bottom fibre, mid-span (element average away from the load patch)
    return rep


def beam(step='beam.step', z_top=21.5, tag='rev1', support='line'):
    m = mesh_step(os.path.join(HERE, step), h=H_BEAM[0], h_min=0.5, refine=[(4, -25, -0.1, 86, 25, z_top + 0.5, H_BEAM[1])])
    print('beam mesh', m.p.shape[1], 'vertices', m.t.shape[1], 'tets', flush=True)
    near = lambda a, v, tol=0.05: np.abs(a - v) < tol
    load = lambda x, y, z: near(z, z_top) & ((x - 45.0)**2 + y**2 < 26.075**2)
    on_pad = lambda x: (np.abs(x - 26) < 7.01) | (np.abs(x - 44) < 7.01) | (np.abs(x - 62) < 7.01)
    loads = [(load, (0, 0, -F_DESIGN))]
    if support == 'line':
        # simple support (the pads can tip on the deck): uz on a line along each pad row, uy on one end, ux on one pad
        line = lambda x, y, z: near(z, 0.0, 0.02) & (np.abs(np.abs(y) - Y_SUP) < 0.45) & on_pad(x)
        line_pos = lambda x, y, z: line(x, y, z) & (y > 0)
        line_mid = lambda x, y, z: line(x, y, z) & (y > 0) & (np.abs(x - 44) < 7.01)
        fixes = [(line, (2,), 'node'), (line_pos, (1,), 'node'), (line_mid, (0,), 'node')]
    elif support == 'strip':
        ends = lambda x, y, z: near(z, 0.0) & (np.abs(y) > 41.65)
        ends_pos = lambda x, y, z: ends(x, y, z) & (y > 0)
        ends_mid = lambda x, y, z: ends(x, y, z) & (y > 0) & (np.abs(x - 44) < 7.01)
        fixes = [(ends, (2,)), (ends_pos, (1,)), (ends_mid, (0,))]
    else:
        # pads sitting flat on the deck: uz on the whole pad faces (bracketing model for the support zone)
        pads = lambda x, y, z: near(z, 0.0)
        pads_pos = lambda x, y, z: near(z, 0.0) & (y > 0)
        pads_mid = lambda x, y, z: near(z, 0.0) & (y > 0) & (np.abs(x - 44) < 7.01)
        fixes = [(pads, (2,)), (pads_pos, (1,)), (pads_mid, (0,))]
    u, ib, vm, disp, rep = solve(m, loads, fixes, 'strike beam %s (%s supports), 3 kg design load' % (tag, support))
    rep['F'] = F_DESIGN
    np.savez_compressed(os.path.join(HERE, 'beam_%s_%s_result.npz' % (tag, support)), p=m.p, t=m.t, vm=vm, disp=disp)
    return rep


def plate(name='plate_p16_web9.step', tag='web9'):
    m = mesh_step(os.path.join(HERE, name), h=1.8, h_min=0.6, refine=[(8, -16, -3, 112, 52, 4, 1.3)])
    print('plate mesh', m.p.shape[1], 'vertices', m.t.shape[1], 'tets', flush=True)
    near = lambda a, v, tol=0.05: np.abs(a - v) < tol
    segs = [(19.0, 33.0), (37.0, 51.0), (55.0, 69.0)]
    loads = [(lambda x, y, z, a=a, b=b: near(y, 50.0) & (x > a) & (x < b), (0, -F_DESIGN / 2 / 3, 0)) for a, b in segs]
    skid_r = lambda x, y, z: near(y, -30.6) & (x > -6) & (x < 13)
    skid_f = lambda x, y, z: near(y, -29.6) & (x > 110) & (x < 133)
    # out-of-plane restraint where the box structure holds the plate: top edge (top deck), floor and e-deck tab slots
    top_edge = lambda x, y, z: near(y, 50.0)
    slots = lambda x, y, z: (((y > -21.9) & (y < -18.9) & (((x > 61.5) & (x < 78.5)) | ((x > 83.5) & (x < 100.5)))) |
                             ((y > 11.2) & (y < 13.8) & (((x > 47.5) & (x < 64.5)) | ((x > 95.5) & (x < 108.5)))))
    fixes = [(skid_r, (0, 1, 2)), (skid_f, (1, 2)), (top_edge, (2,)), (slots, (2,))]
    u, ib, vm, disp, rep = solve(m, loads, fixes, 'side plate P16 (%s), 3 kg design load' % tag)
    rep['F_plate'] = F_DESIGN / 2
    np.savez_compressed(os.path.join(HERE, 'plate_%s_result.npz' % tag), p=m.p, t=m.t, vm=vm, disp=disp)
    return rep


if __name__ == '__main__':
    what = sys.argv[1] if len(sys.argv) > 1 else 'all'
    out = {}
    path = os.path.join(HERE, 'results.json')
    if os.path.exists(path): out = json.load(open(path))
    if what in ('validate', 'all'): out['validate'] = validate(); print(json.dumps(out['validate'], indent=1))
    if what in ('beam', 'all'): out['beam'] = beam(); print(json.dumps(out['beam'], indent=1))
    if what == 'beam2': out['beam_rev2_line'] = beam('beam_rev2.step', 23.0, 'rev2', 'line'); print(json.dumps(out['beam_rev2_line'], indent=1))
    if what == 'beam2pad': out['beam_rev2_pad'] = beam('beam_rev2.step', 23.0, 'rev2', 'pad'); print(json.dumps(out['beam_rev2_pad'], indent=1))
    if what in ('plate', 'all'): out['plate_web9'] = plate(); print(json.dumps(out['plate_web9'], indent=1))
    if what == 'plate_wall': out['plate_wall'] = plate('plate_p16_wall.step', 'wall'); print(json.dumps(out['plate_wall'], indent=1))
    if what == 'plate_wall2': out['plate_wall2'] = plate('plate_p16_wall2.step', 'wall2'); print(json.dumps(out['plate_wall2'], indent=1))
    if what == 'beam3': out['beam_rev3_line'] = beam('beam_rev3.step', 21.5, 'rev3', 'line'); print(json.dumps(out['beam_rev3_line'], indent=1))
    if what == 'beam3strip': out['beam_rev3_strip'] = beam('beam_rev3.step', 21.5, 'rev3', 'strip'); print(json.dumps(out['beam_rev3_strip'], indent=1))
    if what == 'plate_wall3': out['plate_wall3'] = plate('plate_p16_wall3.step', 'wall3'); print(json.dumps(out['plate_wall3'], indent=1))
    if what == 'plate55': out['plate_web55'] = plate('plate_p16_web55.step', 'web5.5'); print(json.dumps(out['plate_web55'], indent=1))
    json.dump(out, open(path, 'w'), indent=1)


# ------------------------------------------------------------------ rev 4 (after review): lattice pedestal d50, final plate
BEAM_STEP = 'beam_rev7.step'


def beam4(support='strip', h=(1.8, 1.1)):
    m = mesh_step(os.path.join(HERE, BEAM_STEP), h=h[0], h_min=0.4, refine=[(4, -25, -0.1, 86, 25, 22, h[1])])
    print('beam4 mesh', m.p.shape[1], 'vertices', m.t.shape[1], 'tets', flush=True)
    near = lambda a, v, tol=0.05: np.abs(a - v) < tol
    loads = [(lambda x, y, z: near(z, 21.5) & ((x - 45.0)**2 + y**2 < 25.0**2), (0, 0, -F_DESIGN))]
    on_pad = lambda x: (np.abs(x - 26) < 7.01) | (np.abs(x - 44) < 7.01) | (np.abs(x - 62) < 7.01)
    if support == 'strip':      # strip ends bear on the deck over the plates (|y| 41.65..46.65)
        ends = lambda x, y, z: near(z, 0.0) & (np.abs(y) > 41.65)
        fixes = [(ends, (2,)), (lambda x, y, z: ends(x, y, z) & (y > 0), (1,)), (lambda x, y, z: ends(x, y, z) & (y > 0) & (np.abs(x - 44) < 7.01), (0,))]
    else:                       # line supports at |y| = 44.15 (upper bound on mid-span bending)
        line = lambda x, y, z: near(z, 0.0, 0.02) & (np.abs(np.abs(y) - Y_SUP) < 0.45) & on_pad(x)
        fixes = [(line, (2,), 'node'), (lambda x, y, z: line(x, y, z) & (y > 0), (1,), 'node'), (lambda x, y, z: line(x, y, z) & (y > 0) & (np.abs(x - 44) < 7.01), (0,), 'node')]
    u, ib, vm, disp, rep = solve(m, loads, fixes, 'strike beam rev4 (%s), 3 kg' % support)
    np.savez_compressed(os.path.join(HERE, 'beam_rev4_%s_result.npz' % support), p=m.p, t=m.t, vm=vm, disp=disp)
    return rep


def plate4():
    m = mesh_step(os.path.join(HERE, 'plate_p16_rev4.step'), h=1.8, h_min=0.4, refine=[(-12, -34, -3, 135, 52, 4, 1.2)])
    print('plate4 mesh', m.p.shape[1], 'vertices', m.t.shape[1], 'tets', flush=True)
    near = lambda a, v, tol=0.05: np.abs(a - v) < tol
    segs = [(19.0, 33.0), (37.0, 51.0), (55.0, 69.0)]
    loads = [(lambda x, y, z, a=a, b=b: near(y, 50.0) & (x > a) & (x < b), (0, -F_DESIGN / 2 / 3, 0)) for a, b in segs]
    skid_r = lambda x, y, z: near(y, -32.6) & (x > -6) & (x < 13)
    # front: the roller screw bears on the lower half of its hole (d3.2 at X 125, Z -18.6)
    roller = lambda x, y, z: (np.abs(np.hypot(x - 125.0, y + 18.6) - 1.6) < 0.08) & (y < -18.6)
    top_edge = lambda x, y, z: near(y, 50.0)
    slots = lambda x, y, z: (((y > -21.9) & (y < -18.9) & (((x > 61.5) & (x < 78.5)) | ((x > 83.5) & (x < 100.5)))) |
                             ((y > 11.2) & (y < 13.8) & (((x > 47.5) & (x < 64.5)) | ((x > 95.5) & (x < 108.5)))))
    fixes = [(skid_r, (0, 1, 2)), (roller, (1, 2)), (top_edge, (2,)), (slots, (2,))]
    u, ib, vm, disp, rep = solve(m, loads, fixes, 'side plate rev4, 3 kg')
    np.savez_compressed(os.path.join(HERE, 'plate_rev4_result.npz'), p=m.p, t=m.t, vm=vm, disp=disp)
    return rep


K_DECK = 230.0      # N/mm^3: 2 mm deck + ~10 mm of the 3 mm plate edge in compression under the strip ends (E / 12 mm)
K_FLOOR = 900.0     # N/mm^3: skid on a hard floor (E / 3 mm)
PLATE_STEP, SKID_Y = 'plate_p16_rev6.step', -30.6      # final plate; the 2 mm skid shoe is a separate clip-on part


def beam5():
    m = mesh_step(os.path.join(HERE, BEAM_STEP), h=1.8, h_min=0.4, refine=[(4, -25, -0.1, 86, 25, 22, 1.1)])
    near = lambda a, v, tol=0.05: np.abs(a - v) < tol
    loads = [(lambda x, y, z: near(z, 21.5) & ((x - 45.0)**2 + y**2 < 25.0**2), (0, 0, -F_DESIGN))]
    on_plate = lambda x, y, z: near(z, 0.0) & (np.abs(y) > 43.65)
    springs = [(on_plate, (0.1 * K_DECK, 0.1 * K_DECK, K_DECK))]
    u, ib, vm, disp, rep = solve(m, loads, [], 'strike beam rev5, elastic bearing on the plates, 3 kg', springs)
    np.savez_compressed(os.path.join(HERE, 'beam_rev4_elastic_result.npz'), p=m.p, t=m.t, vm=vm, disp=disp)
    return rep


def plate5(fill=(), tag='plate_rev4'):
    m = mesh_step(os.path.join(HERE, PLATE_STEP), h=1.8, h_min=0.4, refine=[(-12, -34, -3, 135, 52, 4, 1.2)], fill=fill)
    near = lambda a, v, tol=0.05: np.abs(a - v) < tol
    segs = [(19.0, 33.0), (37.0, 51.0), (55.0, 69.0)]
    loads = [(lambda x, y, z, a=a, b=b: near(y, 50.0) & (x > a) & (x < b), (0, -F_DESIGN / 2 / 3, 0)) for a, b in segs]
    skid_r = lambda x, y, z: near(y, SKID_Y) & (x > -6) & (x < 13)
    roller = lambda x, y, z: (np.abs(np.hypot(x - 125.0, y + 18.6) - 1.6) < 0.08) & (y < -18.6)
    top_edge = lambda x, y, z: near(y, 50.0)
    slots = lambda x, y, z: (((y > -21.9) & (y < -18.9) & (((x > 61.5) & (x < 78.5)) | ((x > 83.5) & (x < 100.5)))) |
                             ((y > 11.2) & (y < 13.8) & (((x > 47.5) & (x < 64.5)) | ((x > 95.5) & (x < 108.5)))))
    springs = [(skid_r, (0.1 * K_FLOOR, K_FLOOR, 0.1 * K_FLOOR)), (roller, (0.1 * K_FLOOR, K_FLOOR, 0.1 * K_FLOOR))]
    fixes = [(top_edge, (2,)), (slots, (2,))]
    u, ib, vm, disp, rep = solve(m, loads, fixes, 'side plate rev4, elastic skid + roller pin, 3 kg', springs)
    np.savez_compressed(os.path.join(HERE, tag + '_result.npz'), p=m.p, t=m.t, vm=vm, disp=disp)
    return rep


if __name__ == '__main__' and len(sys.argv) > 1 and sys.argv[1] == 'plate5bore':
    rep = plate5(fill=[(0.0, 0.0, -2.5, 3.0, 6.53)], tag='plate_rev4_bore')
    print(json.dumps({k: v for k, v in rep.items() if k != 'regions'}, indent=1))


if __name__ == '__main__' and len(sys.argv) > 1 and sys.argv[1] in ('beam5', 'plate5'):
    path = os.path.join(HERE, 'results.json'); out = json.load(open(path))
    key = {'beam5': 'beam_rev5_elastic', 'plate5': 'plate_rev4_elastic'}[sys.argv[1]]
    out[key] = beam5() if sys.argv[1] == 'beam5' else plate5()
    json.dump(out, open(path, 'w'), indent=1); print(json.dumps({k: v for k, v in out[key].items() if k != 'regions'}, indent=1))


if __name__ == '__main__' and len(sys.argv) > 1 and sys.argv[1] in ('beam4', 'beam4line', 'plate4'):
    path = os.path.join(HERE, 'results.json'); out = json.load(open(path))
    key = {'beam4': 'beam_rev4_strip', 'beam4line': 'beam_rev4_line', 'plate4': 'plate_rev4'}[sys.argv[1]]
    out[key] = beam4('strip') if sys.argv[1] == 'beam4' else beam4('line') if sys.argv[1] == 'beam4line' else plate4()
    json.dump(out, open(path, 'w'), indent=1); print(json.dumps({k: v for k, v in out[key].items() if k != 'regions'}, indent=1))

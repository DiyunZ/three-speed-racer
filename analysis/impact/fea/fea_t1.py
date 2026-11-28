"""Linear-elastic screening of the T1 TPU-roof parts (STEP from Fusion -> gmsh -> scikit-fem P2, solver from benchmark4/fea/fea.py).

Units mm / N / MPa, car coordinates. PLA = course 25 % grid values (E 2760, nu 0.36, yield 28.1).
Design load: 3 kg from 250 mm on the TPU pedestal, peak F = m g (h + s) / (eta s) = 1932 N (s = 6 mm, eta = 0.65, BM4 report).
Off-centre hits are modelled as a linearly varying pedestal pressure whose resultant sits e mm from the centre
(pressure clipped at zero where the lattice would lift off), as in the BM4 report.

Run:  python fea_t1.py beam beam_v1.step [h]
"""
import json, math, os, sys
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import fea as F  # noqa: E402

SY = F.SY
F3 = 1932.0
C = (45.0, 0.0)
Z_DECK = 52.0


def near(a, v, tol=0.05):
    return np.abs(a - v) < tol


def pressure_loads(region, mesh, Ftot, e=(0.0, 0.0), nbin=24):
    """Split the facets of `region` into bins along the offset direction and give each bin a uniform traction so that
    the total is Ftot (downwards) and the resultant sits at C + e. Returns a list of (pred, force) for F.solve."""
    mid = mesh.p[:, mesh.facets].mean(axis=1)
    bf = mesh.boundary_facets()
    sel = bf[region(*mid[:, bf])]
    pts = mesh.p[:, mesh.facets[:, sel]]                        # (3, 3, n)
    a = np.cross(pts[:, 1] - pts[:, 0], pts[:, 2] - pts[:, 0], axis=0)
    area = 0.5 * np.linalg.norm(a, axis=0)
    cx, cy = mid[0, sel] - C[0], mid[1, sel] - C[1]
    en = math.hypot(*e)
    if en < 1e-9:
        return [(region, (0.0, 0.0, -Ftot))], {'offset': [0.0, 0.0], 'bins': 1}
    ux, uy = e[0] / en, e[1] / en
    s = cx * ux + cy * uy
    lo, hi = s.min() - 1e-6, s.max() + 1e-6
    edges = np.linspace(lo, hi, nbin + 1)
    b = np.clip(np.digitize(s, edges) - 1, 0, nbin - 1)
    Ab = np.array([area[b == i].sum() for i in range(nbin)])
    sb = np.array([(area[b == i] * s[b == i]).sum() / max(Ab[i], 1e-12) for i in range(nbin)])
    # find slope k so that the clipped linear pressure has resultant offset en
    def offset(k):
        w = np.maximum(0.0, 1.0 + k * sb) * Ab
        return (w * sb).sum() / w.sum()
    k0, k1 = 0.0, 1.0
    while offset(k1) < en and k1 < 1e3:
        k1 *= 2
    for _ in range(80):
        km = 0.5 * (k0 + k1)
        if offset(km) < en: k0 = km
        else: k1 = km
    w = np.maximum(0.0, 1.0 + k1 * sb) * Ab
    Fb = Ftot * w / w.sum()
    loads = []
    for i in range(nbin):
        if w[i] <= 0 or Ab[i] <= 0:
            continue
        lo_i, hi_i = edges[i], edges[i + 1]
        pred = (lambda lo_i, hi_i: (lambda x, y, z: region(x, y, z) & ((x - C[0]) * ux + (y - C[1]) * uy >= lo_i) & ((x - C[0]) * ux + (y - C[1]) * uy < hi_i)))(lo_i, hi_i)
        loads.append((pred, (0.0, 0.0, -float(Fb[i]))))
    return loads, {'offset': [float(e[0]), float(e[1])], 'bins': len(loads), 'k_per_mm': float(k1), 'p_ratio_max_min': float(w.max() / max(w[w > 0].min(), 1e-12))}


def summarize(mesh, vm_el, rep, exclude=None):
    """FS from the raw element maximum, and with elements within 3 mm of the idealised support lines excluded."""
    cen = mesh.p[:, mesh.t].mean(axis=1)
    out = dict(FS_raw=float(SY / vm_el.max()), vm_max=float(vm_el.max()), at_raw=[round(float(v), 2) for v in cen[:, vm_el.argmax()]],
               FS_p999=float(SY / np.percentile(vm_el, 99.9)), u_max=rep['u_max'])
    if exclude is not None:
        keep = ~exclude(*cen)
        out['FS_3mm_rule'] = float(SY / vm_el[keep].max())
        out['vm_3mm_rule'] = float(vm_el[keep].max())
        out['at_3mm_rule'] = [round(float(v), 2) for v in cen[:, np.where(keep)[0][vm_el[keep].argmax()]]]
    return out


def beam(step, h=1.6, cases=None, bosses=((14.6, 30.4), (75.4, 30.4), (14.6, -30.4), (75.4, -30.4)), tag='v1', r_ped=39.0, k_boss=200.0, h_boss=None, extra=()):
    z_top = Z_DECK + 21.5
    ref = [(0, -50, Z_DECK - 0.1, 90, 50, z_top + 2, h * 0.7)]
    if h_boss:                                            # fine box over the full height of the boss the +X +Y offsets load most, memory!
        bx, by = bosses[1]                                # (review 3 M7: the old box stopped at deck + 8, the hot spot is at deck + 8.8)
        ref += [(bx - 6, by - 6, Z_DECK - 0.1, bx + 6, by + 6, Z_DECK + 18.5, h_boss)]
        ref += [tuple(b_) + (h_boss,) for b_ in extra]
    m = F.mesh_step(os.path.join(HERE, 'fea', step), h=h, h_min=min(0.5, h_boss or 0.5), refine=ref)
    print('beam mesh', m.p.shape[1], 'vertices', m.t.shape[1], 'tets', flush=True)
    pad = lambda x, y, z: near(z, z_top) & ((x - C[0])**2 + (y - C[1])**2 < r_ped**2)
    y_sup = 45.15
    line = lambda x, y, z: near(z, Z_DECK, 0.02) & (np.abs(np.abs(y) - y_sup) < 0.45)
    line_pos = lambda x, y, z: line(x, y, z) & (y > 0)
    line_mid = lambda x, y, z: line(x, y, z) & (y > 0) & (np.abs(x - C[0]) < 3.0)
    boss = lambda x, y, z: near(z, Z_DECK, 0.02) & np.any([(x - bx)**2 + (y - by)**2 < 4.0**2 for bx, by in bosses], axis=0)
    excl = lambda x, y, z: (np.abs(np.abs(y) - y_sup) < 3.0) & (z < Z_DECK + 3.0)
    excl_b = lambda x, y, z: excl(x, y, z) | (np.any([(x - bx)**2 + (y - by)**2 < 7.0**2 for bx, by in bosses], axis=0) & (z < Z_DECK + 3.0))
    cases = cases or [('centre', (0, 0), 'walls'), ('offx8', (8, 0), 'walls'), ('offy8', (0, 8), 'walls'), ('offxy8', (8, 8), 'walls'),
                      ('centre', (0, 0), 'walls+boss_springs'), ('offxy8', (8, 8), 'walls+boss_springs')]
    # boss springs: the 2 mm deck skin under each screw boss as a Winkler pad of k_boss N/mm in total (Fable review M6)
    a_boss = math.pi * (4.0**2 - 1.3**2)
    res = {}
    for name, e, sup in cases:
        loads, linfo = pressure_loads(pad, m, F3, e)
        fixes = [(line, (2,), 'node'), (line_pos, (1,), 'node'), (line_mid, (0,), 'node')]
        springs = ()
        if sup == 'walls+bosses':
            fixes.append((boss, (2,)))
        elif sup == 'walls+boss_springs':
            springs = [(boss, (0.0, 0.0, k_boss / a_boss))]
        u, ib, vm, disp, rep = F.solve(m, loads, fixes, 'T30 beam %s %s %s' % (tag, name, sup), springs=springs)
        s = summarize(m, vm, rep, excl_b if sup.startswith('walls+boss') else excl)
        if springs:                                       # boss forces from the mean boss-face settlement
            P_ = m.p
            fb = []
            for bx, by in bosses:
                sel = near(P_[2], Z_DECK, 0.02) & ((P_[0] - bx)**2 + (P_[1] - by)**2 < 4.0**2)
                fb.append(round(float(-k_boss * disp[sel, 2].mean()), 1))
            s['boss_force_N'] = fb
        s.update(load=linfo, support=sup, nodes=rep['nodes'], tets=rep['tets'], cg=rep['cg_iterations'], applied=rep['applied_load_N'])
        key = '%s_%s' % (name, sup)
        res[key] = s
        np.savez_compressed(os.path.join(HERE, 'fea', 'beam_%s_%s.npz' % (tag, key)), p=m.p, t=m.t, vm=vm, disp=disp)
        print(key, json.dumps({k: s[k] for k in ('FS_raw', 'FS_3mm_rule', 'at_3mm_rule', 'FS_p999', 'u_max') if k in s}), flush=True)
    json.dump(res, open(os.path.join(HERE, 'fea', 'beam_%s.json' % tag), 'w'), indent=1)
    return res


def cap(step, h=1.2, tag='v1', d_ped=70.0, z_under=83.3, t=7.0, cases=None):
    """Cap loaded by the weight face on top and by the crushing pedestal underneath (plateau: pressure set by
    equilibrium, linear with the same resultant offset as the weight). Self-equilibrated; 3-2-1 point restraints."""
    m = F.mesh_step(os.path.join(HERE, 'fea', step), h=h, h_min=0.4)
    print('cap mesh', m.p.shape[1], 'vertices', m.t.shape[1], 'tets', flush=True)
    z_top = z_under + t
    cases = cases or [(52.15, (0, 0)), (52.15, (8, 0)), (52.15, (8, 8)), (58.75, (8, 8)), (38.0, (0, 0)), (38.0, (8, 8))]
    res = {}
    under = lambda x, y, z: near(z, z_under) & ((x - C[0])**2 + (y - C[1])**2 < (d_ped / 2)**2)
    # 3-2-1 restraint on three points of the top rim (outside every weight footprint)
    r_out = 39.0
    pts = [(C[0] + r_out * math.cos(a), C[1] + r_out * math.sin(a)) for a in (math.radians(90), math.radians(210), math.radians(330))]
    def pt(i, tol=1.2):
        return lambda x, y, z: near(z, z_top, 0.05) & ((x - pts[i][0])**2 + (y - pts[i][1])**2 < tol**2)
    for d, e in cases:
        top = lambda x, y, z, d=d, e=e: near(z, z_top) & ((x - C[0] - e[0])**2 + (y - C[1] - e[1])**2 < (d / 2)**2)
        loads = [(top, (0.0, 0.0, -F3))]
        up, linfo = pressure_loads(under, m, -F3, e)                 # negative total = upward
        loads += up
        fixes = [(pt(0), (0, 1, 2), 'node'), (pt(1), (1, 2), 'node'), (pt(2), (2,), 'node')]
        u, ib, vm, disp, rep = F.solve(m, loads, fixes, 'T32 cap %s D%g e%s' % (tag, d, e))
        cen = m.p[:, m.t].mean(axis=1)
        far = ~np.any([(cen[0] - px)**2 + (cen[1] - py)**2 < 3.0**2 for px, py in pts], axis=0)
        s = dict(FS_raw=float(SY / vm.max()), FS_away_from_restraints=float(SY / vm[far].max()),
                 at=[round(float(v), 2) for v in cen[:, np.where(far)[0][vm[far].argmax()]]], u_max=rep['u_max'],
                 applied=rep['applied_load_N'], load=linfo)
        key = 'D%g_e%g_%g' % (d, e[0], e[1])
        res[key] = s
        print(key, json.dumps({k: s[k] for k in ('FS_raw', 'FS_away_from_restraints', 'at', 'u_max', 'applied')}), flush=True)
    json.dump(res, open(os.path.join(HERE, 'fea', 'cap_%s.json' % tag), 'w'), indent=1)
    return res


# plate screw holes (car X, Z) that tie the plate sideways, as in buckle_t1.py
SCREW_HOLES = ((103.0, 46.0), (137.0, 5.5), (-42.5, 34.0), (-42.5, 12.0), (-19.0, 29.5))
# (x0, z0, x1, z1) round the slot ENDS only: boxes along the whole slots gave 380-420k tets, about 20 GB per process
SLOT_BOXES = tuple((xe - 3.5, 9.5, xe + 3.5, 15.5) for xe in (47.25, 64.75, 95.25, 108.75)) + \
             tuple((xe - 3.5, -24.0, xe + 3.5, -17.5) for xe in (60.95, 79.05, 82.95, 101.05))


def mesh_with_bearing(path, h, sg, r_bore=6.525, y_in=43.65, y_out=49.15, h_slot=None, box=None, curv=12):
    """Plate mesh with the pressed-in F686ZZ axle bearing modelled as a PLA plug filling the bore at (0, 0).
    h_slot: element size inside SLOT_BOXES (the R1 slot corners need about 0.4 mm to converge); box: one more (x0, z0, x1, z1) at h_slot."""
    import gmsh
    import skfem as fem
    gmsh.initialize(); gmsh.option.setNumber('General.Terminal', 0)
    gmsh.model.add('p')
    gmsh.model.occ.importShapes(path); gmsh.model.occ.synchronize()
    y0 = sg * y_in if sg > 0 else sg * y_out
    gmsh.model.occ.addCylinder(0.0, y0, 0.0, 0.0, y_out - y_in, 0.0, r_bore)
    gmsh.model.occ.synchronize()
    vols = gmsh.model.getEntities(3)
    gmsh.model.occ.fuse([vols[0]], vols[1:]); gmsh.model.occ.synchronize()
    gmsh.option.setNumber('Mesh.MeshSizeMax', h); gmsh.option.setNumber('Mesh.MeshSizeMin', min(0.4, h_slot or 0.4))
    gmsh.option.setNumber('Mesh.MeshSizeFromCurvature', curv); gmsh.option.setNumber('Mesh.Algorithm3D', 10)
    gmsh.option.setNumber('Mesh.Optimize', 1)
    if h_slot:
        fl = []
        for x0, z0, x1, z1 in SLOT_BOXES + (tuple(box[i:i + 4] for i in range(0, len(box), 4)) if box else ()):   # box: 4 numbers per box
            f = gmsh.model.mesh.field.add('Box')
            for k, v in (('VIn', h_slot), ('VOut', h), ('XMin', x0), ('XMax', x1), ('YMin', -60.0), ('YMax', 60.0), ('ZMin', z0), ('ZMax', z1), ('Thickness', 2.5)):
                gmsh.model.mesh.field.setNumber(f, k, v)
            fl.append(f)
        fm = gmsh.model.mesh.field.add('Min'); gmsh.model.mesh.field.setNumbers(fm, 'FieldsList', fl)
        gmsh.model.mesh.field.setAsBackgroundMesh(fm)
    gmsh.model.mesh.generate(3)
    tags, coords, _ = gmsh.model.mesh.getNodes()
    X = coords.reshape(-1, 3); idx = {t: i for i, t in enumerate(tags)}
    et, etags, enodes = gmsh.model.mesh.getElements(3)
    tets = np.array([idx[t] for t in enodes[list(et).index(4)]]).reshape(-1, 4)
    gmsh.finalize()
    used = np.unique(tets); remap = -np.ones(len(X), dtype=int); remap[used] = np.arange(len(used))
    return fem.MeshTet(X[used].T.copy(), remap[tets].T.copy())


def plate(step, side='L', h=1.5, tag='v1', skid=(-4.0, 18.0, -32.6), roller=(125.0, -18.6, 1.6), beam_x=(4.0, 86.0), k_floor=900.0, only=None, h_slot=None, box=None, strip=46.65, curv=12, lat=0.0, hole_top=0.0, lat_r=0.0, hold_hub=0.0):
    """Side plate carrying its share of the beam reaction (deck bearing strip on the plate top, z = 50, inner 3 mm),
    standing on the rear skid foot (rigid floor after the skid shoe) and hanging on the front-roller screw.
    Cases: centre share 966 N, near-side share with an 8 mm lateral offset 1138 N, and both with an 8 mm X offset."""
    sg = 1.0 if side == 'L' else -1.0
    y_in, y_deck = 43.65, strip                           # strip: outer limit of the loaded strip. Web centre 45.15; old plates 45.85 (0.8 chamfer)
    m = mesh_with_bearing(os.path.join(HERE, 'fea', step), h, sg, h_slot=h_slot, box=box, curv=curv)
    print('plate %s mesh' % side, m.p.shape[1], 'vertices', m.t.shape[1], 'tets', flush=True)
    yy = lambda y: sg * y
    top = lambda x, y, z: near(z, 50.0) & (x > beam_x[0]) & (x < beam_x[1]) & (yy(y) > y_in - 0.01) & (yy(y) < y_deck)
    floor = lambda x, y, z: near(z, skid[2]) & (x > skid[0]) & (x < skid[1])
    hole = lambda x, y, z: ((x - roller[0])**2 + (z - roller[1])**2 < (roller[2] + 0.05)**2) & (z < roller[1] + 0.3)
    if hole_top:                                          # the screw pushes UP on the plate, so it bears on the top of the hole (review 5 M1; the lower half is the old default)
        hole = lambda x, y, z: ((x - roller[0])**2 + (z - roller[1])**2 < (roller[2] + 0.05)**2) & (z > roller[1] - 0.3)
    top_line = lambda x, y, z: near(z, 50.0) & (x > beam_x[0]) & (x < beam_x[1])
    res = {}
    allc = (('centre', 966.0, 0.0), ('offy8', 1138.0, 0.0), ('offx8', 966.0, 8.0), ('offr8', 1087.1, 5.66), ('offxy8', 1138.0, 8.0),
            ('offxm8', 966.0, -8.0), ('offrm8', 1087.1, -5.66),   # rearward cases: only on request via only=, the shoe-rib root governs them (review 3 M4)
            ('offr12', 1148.0, 8.49), ('offr18', 1238.0, 12.73), ('offx18', 966.0, 18.0), ('offy18', 1351.0, 0.0),   # larger offsets in case the real rig allows them
            ('offxym8', 1138.0, -8.0), ('offrm12', 1148.0, -8.49), ('offrm18', 1238.0, -12.73), ('offxm18', 966.0, -18.0))   # the same rearward: U1 stands in that path (2026-11-02)
    if not only:
        allc = allc[:5]
    for name, Fs, ex in [c for c in allc if not only or c[0] in only]:
        loads, linfo = pressure_loads(top, m, Fs, (ex, 0.0))
        if k_floor:                                       # elastic floor under the skid (shoe + floor compliance, BM4: 900 N/mm3)
            fixes = [(hole, (0, 2)), (top_line, (1,)), (floor, (1,)), (lambda x, y, z: floor(x, y, z) & (x < skid[0] + 3.0), (0,))]
            springs = [(floor, (0.0, 0.0, k_floor))]
            if lat:                                       # review 5 M3: sideways friction on the sole (N, + outwards); top edge and the M3 screws hold sideways (top edge alone is a hinge: 91 mm)
                fixes = [fx for fx in fixes if not (fx[0] is floor and fx[1] == (1,))]
                fixes = fixes + [(lambda x, y, z, sx=sx, sz=sz: (x - sx)**2 + (z - sz)**2 < 1.75**2, (1,)) for sx, sz in SCREW_HOLES]
                loads = loads + [(floor, (0.0, sg * lat, 0.0))]
                if hold_hub:                              # the axle stack also holds the bearing sideways (inward); bracket for the top-edge-and-screws case
                    fixes = fixes + [(lambda x, y, z: x**2 + z**2 < (6.6 if hold_hub == 1 else hold_hub)**2, (1,))]   # hold_hub > 1: radius of the held disc (small = pinned, the bearing can tilt)
            if lat_r:                                     # sideways friction on the roller, into the plate at the roller boss (N, + outwards); only the top edge and screws added
                fixes = fixes + [(lambda x, y, z, sx=sx, sz=sz: (x - sx)**2 + (z - sz)**2 < 1.75**2, (1,)) for sx, sz in SCREW_HOLES]
                loads = loads + [(hole, (0.0, sg * lat_r, 0.0))]
        else:
            fixes = [(floor, (2,)), (hole, (0, 2)), (top_line, (1,)), (floor, (1,)), (lambda x, y, z: floor(x, y, z) & (x < skid[0] + 3.0), (0,))]
            springs = ()
        u, ib, vm, disp, rep = F.solve(m, loads, fixes, 'T%s plate %s %s' % ('16' if side == 'L' else '17', tag, name), springs=springs)
        cen = m.p[:, m.t].mean(axis=1)
        x, y, z = cen
        d_floor = np.where((x > skid[0] - 3) & (x < skid[1] + 3), np.abs(z - skid[2]), 99.0)
        d_hole = np.hypot(x - roller[0], z - roller[1]) - roller[2]
        d_load = np.where((x > beam_x[0] - 3) & (x < beam_x[1] + 3), np.abs(z - 50.0), 99.0)
        keep = (d_floor > 3.0) & (d_hole > 3.0) & (d_load > 3.0)
        keep2 = (d_floor > 2.0) & (d_hole > 2.0) & (d_load > 2.0)
        i = np.where(keep)[0][vm[keep].argmax()]
        i2 = np.where(keep2)[0][vm[keep2].argmax()]
        s = dict(FS_raw=float(SY / vm.max()), FS_3mm=float(SY / vm[keep].max()), at=[round(float(v), 2) for v in cen[:, i]],
                 FS_2mm=float(SY / vm[keep2].max()), at_2mm=[round(float(v), 2) for v in cen[:, i2]],
                 FS_p999=float(SY / np.percentile(vm, 99.9)), u_max=rep['u_max'], load=linfo, applied=rep['applied_load_N'],
                 floor='elastic %g N/mm3' % k_floor if k_floor else 'rigid')
        res[name] = s
        np.savez_compressed(os.path.join(HERE, 'fea', 'plate%s_%s_%s.npz' % (side, tag, name)), p=m.p, t=m.t, vm=vm, disp=disp)
        print(side, name, json.dumps({k: s[k] for k in ('FS_raw', 'FS_3mm', 'at', 'FS_2mm', 'at_2mm', 'FS_p999', 'u_max', 'floor')}), flush=True)
    json.dump(res, open(os.path.join(HERE, 'fea', 'plate%s_%s.json' % (side, tag)), 'w'), indent=1)
    return res


def cap_cup(step, h=1.1, tag='cup_v1', d_ped=78.0, z_under=83.0, t=8.0, rim_h=3.0, rim=(27.5, 34.0), only=None, refine=None):
    """Cap with a 6 mm payload cup rim. A falling weight either lands on the rim top (face larger than the cup or
    off centre) or inside on the cap floor. Rim cases load the rim-top facets inside the weight face; a 60-degree arc
    case stands in for a tilted landing. The pedestal pressure underneath has its resultant under the load centroid."""
    z_rim = z_under + t + rim_h
    m = F.mesh_step(os.path.join(HERE, 'fea', step), h=h, h_min=0.35, refine=refine)
    print('cap mesh', m.p.shape[1], 'vertices', m.t.shape[1], 'tets', flush=True)
    mid = m.p[:, m.facets].mean(axis=1); bf = m.boundary_facets()
    under = lambda x, y, z: near(z, z_under) & ((x - C[0])**2 + (y - C[1])**2 < (d_ped / 2)**2)
    rim_top = lambda x, y, z: (z > z_rim - 0.6) & ((x - C[0])**2 + (y - C[1])**2 > rim[0]**2) & ((x - C[0])**2 + (y - C[1])**2 < rim[1]**2)
    floor_ = lambda x, y, z: near(z, z_under + t) & ((x - C[0])**2 + (y - C[1])**2 < rim[0]**2)
    r_out = 39.0
    pts = [(C[0] + r_out * math.cos(a), C[1] + r_out * math.sin(a)) for a in (math.radians(90), math.radians(210), math.radians(330))]
    def pt(i, tol=1.2):
        return lambda x, y, z: near(z, z_under + t, 0.05) & ((x - pts[i][0])**2 + (y - pts[i][1])**2 < tol**2)
    def face(d, e):
        return lambda x, y, z: rim_top(x, y, z) & ((x - C[0] - e[0])**2 + (y - C[1] - e[1])**2 < (d / 2)**2)
    def arc(deg, a0=180.0):                               # a0: arc centre angle; the rim gap is at 0 deg (+X)
        return lambda x, y, z: rim_top(x, y, z) & (np.abs((np.degrees(np.arctan2(y - C[1], x - C[0])) - a0 + 180.0) % 360.0 - 180.0) < deg / 2)
    cases = [('rim_D58.75_centre', face(58.75, (0, 0))), ('rim_D58.75_e8', face(58.75, (8, 0))), ('rim_D58.75_em8', face(58.75, (-8, 0))),
             ('rim_D58.75_e5.7x5.7', face(58.75, (5.66, 5.66))), ('rim_D52.15_e8', face(52.15, (8, 0))), ('rim_D52.15_e5.3', face(52.15, (5.3, 0))),
             ('rim_D52.15_em8', face(52.15, (-8, 0))), ('rim_D52.15_ey8', face(52.15, (0, 8))),
             ('rim_arc60_tilted', arc(60.0)), ('rim_arc30_tilted', arc(30.0)), ('rim_end_arc30_tilted', arc(30.0, 47.0)),
             ('floor_D52.15_centre', lambda x, y, z: floor_(x, y, z) & ((x - C[0])**2 + (y - C[1])**2 < 26.075**2)),
             ('floor_D38_centre', lambda x, y, z: floor_(x, y, z) & ((x - C[0])**2 + (y - C[1])**2 < 19.0**2))]
    res = {}
    for name, region in [c for c in cases if not only or c[0] in only]:
        sel = bf[region(*mid[:, bf])]
        if len(sel) == 0:
            print(name, 'no facets'); continue
        P3 = m.p[:, m.facets[:, sel]]
        A = 0.5 * np.linalg.norm(np.cross(P3[:, 1] - P3[:, 0], P3[:, 2] - P3[:, 0], axis=0), axis=0)
        cx = float((A * mid[0, sel]).sum() / A.sum()) - C[0]; cy = float((A * mid[1, sel]).sum() / A.sum()) - C[1]
        loads = [(region, (0.0, 0.0, -F3))]
        up, linfo = pressure_loads(under, m, -F3, (cx, cy))
        loads += up
        fixes = [(pt(0), (0, 1, 2), 'node'), (pt(1), (1, 2), 'node'), (pt(2), (2,), 'node')]
        u, ib, vm, disp, rep = F.solve(m, loads, fixes, 'T32 cup %s %s' % (tag, name))
        cen = m.p[:, m.t].mean(axis=1)
        far = ~np.any([(cen[0] - px)**2 + (cen[1] - py)**2 < 3.0**2 for px, py in pts], axis=0)
        s = dict(FS=float(SY / vm[far].max()), at=[round(float(v), 2) for v in cen[:, np.where(far)[0][vm[far].argmax()]]],
                 contact_area_mm2=round(float(A.sum()), 1), bearing_MPa=round(F3 / float(A.sum()), 1), centroid=[round(cx, 2), round(cy, 2)],
                 u_max=rep['u_max'], applied=rep['applied_load_N'])
        res[name] = s
        print(name, json.dumps({k: s[k] for k in ('FS', 'at', 'contact_area_mm2', 'bearing_MPa', 'centroid', 'u_max')}), flush=True)
    json.dump(res, open(os.path.join(HERE, 'fea', 'cap_%s.json' % tag), 'w'), indent=1)
    return res


def cap_flat(step, h=1.4, tag='flat_v1', d_ped=78.0, z_under=83.0, t=11.0, only=None, refine=None):
    """Flat-topped cap with a payload groove. The weight's flat face lands on the top plane (the groove lies below it), so any
    face size and offset bears on it. Pressure on the underside has its resultant under the load centroid."""
    z_top = z_under + t
    m = F.mesh_step(os.path.join(HERE, 'fea', step), h=h, h_min=0.35, refine=refine)
    print('cap mesh', m.p.shape[1], 'vertices', m.t.shape[1], 'tets', flush=True)
    mid = m.p[:, m.facets].mean(axis=1); bf = m.boundary_facets()
    under = lambda x, y, z: near(z, z_under) & ((x - C[0])**2 + (y - C[1])**2 < (d_ped / 2)**2)
    top = lambda x, y, z: near(z, z_top, 0.02)
    pts = [(C[0] + 38.6 * math.cos(math.radians(a)), C[1] + 38.6 * math.sin(math.radians(a))) for a in (60.0, 300.0, 120.0)]
    def pt(i, tol=1.2):
        return lambda x, y, z: near(z, z_top, 0.05) & ((x - pts[i][0])**2 + (y - pts[i][1])**2 < tol**2)
    def face(d, e):
        return lambda x, y, z: top(x, y, z) & ((x - C[0] - e[0])**2 + (y - C[1] - e[1])**2 < (d / 2)**2)
    def arc(d, deg, a0, band=3.0):                        # tilted first contact: the band just inside the weight's edge, deg wide at angle a0
        def f(x, y, z):
            r = np.hypot(x - C[0], y - C[1])
            return top(x, y, z) & (r < d / 2) & (r > d / 2 - band) & (np.abs((np.degrees(np.arctan2(y - C[1], x - C[0])) - a0 + 180.0) % 360.0 - 180.0) < deg / 2)
        return f
    cases = [('D52.15_centre', face(52.15, (0, 0))), ('D52.15_e5.3', face(52.15, (5.3, 0))), ('D52.15_em5.3', face(52.15, (-5.3, 0))), ('D52.15_ey5.3', face(52.15, (0, 5.3))),
             ('D52.15_e8', face(52.15, (8, 0))), ('D52.15_em8', face(52.15, (-8, 0))), ('D52.15_ey8', face(52.15, (0, 8))),
             ('D58.75_centre', face(58.75, (0, 0))), ('D58.75_e2', face(58.75, (2, 0))), ('D58.75_e8', face(58.75, (8, 0))), ('D58.75_ey8', face(58.75, (0, 8))),
             ('D38_centre', face(38.0, (0, 0))),
             ('D52.15_e18', face(52.15, (18, 0))), ('D52.15_em18', face(52.15, (-18, 0))), ('D52.15_ey18', face(52.15, (0, 18))),   # loose in a collar of about D90
             ('D85_centre', face(85.0, (0, 0))), ('D85_e8', face(85.0, (8, 0))), ('D85_ey8', face(85.0, (0, 8))),                   # weight or ring wider than the cap (course deck video)
             ('arc60_rear', arc(52.15, 60.0, 180.0)), ('arc60_side', arc(52.15, 60.0, 90.0)), ('arc60_front', arc(52.15, 60.0, 0.0)), ('arc30_side', arc(52.15, 30.0, 90.0)), ('arc30_rear', arc(52.15, 30.0, 180.0)),
             ('arc100_rear', arc(52.15, 100.0, 180.0)), ('arc100_front', arc(52.15, 100.0, 0.0))]   # tilted along the groove: the edge bears on the top plane either side of it
    res = {}
    for name, region in [c for c in cases if not only or c[0] in only]:
        sel = bf[region(*mid[:, bf])]
        if len(sel) == 0:
            print(name, 'no facets'); continue
        P3 = m.p[:, m.facets[:, sel]]
        A = 0.5 * np.linalg.norm(np.cross(P3[:, 1] - P3[:, 0], P3[:, 2] - P3[:, 0], axis=0), axis=0)
        cx = float((A * mid[0, sel]).sum() / A.sum()) - C[0]; cy = float((A * mid[1, sel]).sum() / A.sum()) - C[1]
        loads = [(region, (0.0, 0.0, -F3))]
        up, linfo = pressure_loads(under, m, -F3, (cx, cy))
        loads += up
        fixes = [(pt(0), (0, 1, 2), 'node'), (pt(1), (0, 2), 'node'), (pt(2), (2,), 'node')]   # pt0-pt1 runs along Y: u_x at pt1 stops the rotation, u_y would clamp the chord (review 4 M1)
        u, ib, vm, disp, rep = F.solve(m, loads, fixes, 'T32 flat %s %s' % (tag, name))
        cen = m.p[:, m.t].mean(axis=1)
        far = ~np.any([(cen[0] - px)**2 + (cen[1] - py)**2 < 3.0**2 for px, py in pts], axis=0)
        s = dict(FS=float(SY / vm[far].max()), at=[round(float(v), 2) for v in cen[:, np.where(far)[0][vm[far].argmax()]]],
                 contact_area_mm2=round(float(A.sum()), 1), bearing_MPa=round(F3 / float(A.sum()), 1), centroid=[round(cx, 2), round(cy, 2)],
                 u_max=rep['u_max'], applied=rep['applied_load_N'])
        res[name] = s
        print(name, json.dumps({k: s[k] for k in ('FS', 'at', 'contact_area_mm2', 'bearing_MPa', 'centroid', 'u_max')}), flush=True)
    json.dump(res, open(os.path.join(HERE, 'fea', 'cap_%s.json' % tag), 'w'), indent=1)
    return res


if __name__ == '__main__':
    what = sys.argv[1]
    if what == 'beam':                         # optional 5th arg: element size round the bosses; 6th: case names
        cs = None
        if len(sys.argv) > 6:
            allc = {'centre': ('centre', (0, 0), 'walls'), 'offx8': ('offx8', (8, 0), 'walls'), 'offy8': ('offy8', (0, 8), 'walls'),
                    'offxy8': ('offxy8', (8, 8), 'walls'), 'offr8': ('offr8', (5.66, 5.66), 'walls'),
                    'offr12': ('offr12', (8.49, 8.49), 'walls'), 'offr18': ('offr18', (12.73, 12.73), 'walls'), 'offx18': ('offx18', (18, 0), 'walls'), 'offy18': ('offy18', (0, 18), 'walls'),
                    'offxm8': ('offxm8', (-8, 0), 'walls'), 'offxym8': ('offxym8', (-8, 8), 'walls'), 'offrm8': ('offrm8', (-5.66, 5.66), 'walls'), 'offrm18': ('offrm18', (-12.73, 12.73), 'walls'), 'offxm18': ('offxm18', (-18, 0), 'walls')}
            cs = [allc[c] for c in sys.argv[6].split(',')]
        beam(sys.argv[2], h=float(sys.argv[3]) if len(sys.argv) > 3 else 1.6, tag=sys.argv[4] if len(sys.argv) > 4 else 'v1',
             h_boss=float(sys.argv[5]) if len(sys.argv) > 5 else None, cases=cs,
             extra=[tuple(float(v) for v in b_.split(',')) for b_ in sys.argv[7].split(';')] if len(sys.argv) > 7 else ())
    elif what == 'cap':
        cap(sys.argv[2], h=float(sys.argv[3]) if len(sys.argv) > 3 else 1.2, tag=sys.argv[4] if len(sys.argv) > 4 else 'v1')
    elif what == 'cup':
        cap_cup(sys.argv[2], h=float(sys.argv[3]) if len(sys.argv) > 3 else 1.1, tag=sys.argv[4] if len(sys.argv) > 4 else 'cup_v1',
                only=sys.argv[5].split(',') if len(sys.argv) > 5 else None,
                refine=([(60.0, 6.0, 90.0, 80.0, 24.0, 94.5, 0.4)] if sys.argv[6] == 'rimend' else [(62.0, 10.0, 90.0, 74.0, 24.0, 94.5, 0.5), (38.0, -7.0, 82.9, 52.0, 7.0, 86.0, 0.5)]) if len(sys.argv) > 6 else None)
    elif what == 'flat':
        cap_flat(sys.argv[2], h=float(sys.argv[3]) if len(sys.argv) > 3 else 1.4, tag=sys.argv[4] if len(sys.argv) > 4 else 'flat_v1',
                 only=sys.argv[5].split(',') if len(sys.argv) > 5 and sys.argv[5] != 'all' else None,
                 refine=[tuple(float(v) for v in b.split(',')) for b in sys.argv[6].split(';')] if len(sys.argv) > 6 else None)
    elif what == 'plate':                     # extra key=value args: k_floor=0 (rigid), skid=x0,x1,z, beam_x=x0,x1
        kw = {}
        for a in sys.argv[6:]:
            k, v = a.split('=')
            kw[k] = float(v) if k in ('k_floor', 'h_slot', 'strip', 'curv', 'lat', 'hole_top', 'lat_r', 'hold_hub') else (v.split(',') if k == 'only' else tuple(float(t) for t in v.split(',')))
        plate(sys.argv[2], side=sys.argv[3], h=float(sys.argv[4]) if len(sys.argv) > 4 else 1.5, tag=sys.argv[5] if len(sys.argv) > 5 else 'v1', **kw)

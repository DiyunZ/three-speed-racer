"""Rev G (2026-09-29) styling pass on the team master  ME371_GroupProject / Final Project.

Goal: the shell panels read as one designed object instead of a laser-cut box, without moving any functional feature.
Rules: one forward lean (16 deg) for every side window, one window radius (R4), one web (5.5 mm), tops of both window rows
aligned, a wedge nose that starts where the top deck ends, 0.8 mm chamfers on every visible outer edge, two colours
(graphite structure, Illinois orange accents). The side-plate geometry comes from design/src/styling.py, the same numbers
that draw design/img/review/plate_study.svg.

Every change is a named 'Rev G ...' feature at the end of the part's own timeline, so it can be rolled back there.

    import g17styleG as S
    S.edit('P16', save=False)     # apply in memory, report, close without saving
    S.edit('P16')                 # apply and save (skipped if a teammate has the file open)

Functional fixes made on the way
  - USB-B plug could not be inserted (old window bottom Z 19, port Z 15.2-28.8): new USB window contains the plug.
  - Side-plate tab slots were line-to-line with the tabs: every slot is now 0.15 mm larger per side.
  - E-deck front tabs moved from X 118-134 to X 96-108 (room for the USB window).
  - IR receiver gets two M1.7 pilots in the bridge (it had no mount), the unused hood-lug hole and the vestigial slot are gone.
"""
import adsk.core, adsk.fusion, math, json, os, sys, importlib, time
import g17lib as G
import g17optF as F

HERE = os.path.dirname(os.path.abspath(__file__))
SRC = os.path.join(HERE, '..', 'analysis', 'drivetrain')     # styling.py (side-plate window geometry)
if SRC not in sys.path: sys.path.insert(0, SRC)
import styling as ST
importlib.reload(ST)

MM = 0.1
W = 87.3
H = W / 2.0
COLORS = {'graphite': (58, 62, 68), 'orange': (255, 95, 5), 'rubber': (38, 40, 43)}


def P(x, y, z=0.0): return adsk.core.Point3D.create(x * MM, y * MM, z * MM)
def V(mm): return adsk.core.ValueInput.createByReal(mm * MM)


# ---------------------------------------------------------------- sketch helpers
def rpoly(sk, pts, r, to_sketch=None):
    """Closed polygon with every corner rounded (r scalar or per-vertex list): tangent arcs + lines with identical endpoints.
    to_sketch maps a (x, y) tuple to a sketch Point3D (default: part XY plane)."""
    q = to_sketch or (lambda p: P(p[0], p[1]))
    n = len(pts); corners = []
    for i in range(n):
        p0, p1, p2 = pts[i - 1], pts[i], pts[(i + 1) % n]
        v1 = (p0[0] - p1[0], p0[1] - p1[1]); v2 = (p2[0] - p1[0], p2[1] - p1[1])
        l1, l2 = math.hypot(*v1), math.hypot(*v2)
        u1 = (v1[0] / l1, v1[1] / l1); u2 = (v2[0] / l2, v2[1] / l2)
        ang = math.acos(max(-1.0, min(1.0, u1[0] * u2[0] + u1[1] * u2[1])))
        rr = r[i] if isinstance(r, (list, tuple)) else r
        if rr <= 1e-6 or ang > math.pi - 1e-6:
            corners.append((p1, None, p1)); continue
        t = min(rr / math.tan(ang / 2), 0.45 * l1, 0.45 * l2); rad = t * math.tan(ang / 2)
        a = (p1[0] + u1[0] * t, p1[1] + u1[1] * t); b = (p1[0] + u2[0] * t, p1[1] + u2[1] * t)
        bis = (u1[0] + u2[0], u1[1] + u2[1]); lb = math.hypot(*bis); bis = (bis[0] / lb, bis[1] / lb)
        dm = rad / math.sin(ang / 2) - rad
        corners.append((a, (p1[0] + bis[0] * dm, p1[1] + bis[1] * dm), b))
    L = sk.sketchCurves.sketchLines; A = sk.sketchCurves.sketchArcs
    for i in range(n):
        a, m, b = corners[i]
        if m is not None: A.addByThreePoints(q(a), q(m), q(b))
        a2 = corners[(i + 1) % n][0]
        if math.hypot(a2[0] - b[0], a2[1] - b[1]) > 1e-6: L.addByTwoPoints(q(b), q(a2))


def stadium(sk, cx, cy, length, width, horizontal=True, to_sketch=None):
    """Slot of the given length and width centred on (cx, cy); long axis along x (horizontal) or along y."""
    hx, hy = (length / 2, width / 2) if horizontal else (width / 2, length / 2)
    pts = [(cx - hx, cy - hy), (cx + hx, cy - hy), (cx + hx, cy + hy), (cx - hx, cy + hy)]
    rpoly(sk, pts, width / 2 - 1e-3, to_sketch)


def extrude(comp, sk, op, name, dist_mm=None, start_mm=None, all_sym=False, body=None, pick=None):
    profs = adsk.core.ObjectCollection.create()
    for p in sk.profiles:
        if pick is None or pick(p): profs.add(p)
    if profs.count == 0: raise RuntimeError(name + ': no profiles')
    ef = comp.features.extrudeFeatures
    inp = ef.createInput(profs, op)
    if all_sym: inp.setSymmetricExtent(V(40.0), True)          # +-20 mm about the sketch plane ('all' extents did not cut)
    else: inp.setDistanceExtent(False, V(dist_mm))
    if start_mm is not None: inp.startExtent = adsk.fusion.OffsetStartDefinition.create(V(start_mm))
    if body is not None: inp.participantBodies = [body]
    ft = ef.add(inp); ft.name = name
    return ft


def sketch_xy(comp, name):
    sk = comp.sketches.add(comp.xYConstructionPlane); sk.name = name; return sk


def plane_x(comp, x_mm, name):
    pi = comp.constructionPlanes.createInput(); pi.setByOffset(comp.yZConstructionPlane, V(x_mm)); pl = comp.constructionPlanes.add(pi)
    if abs(pl.geometry.origin.x / MM - x_mm) > 1e-6:
        pl.deleteMe(); pi = comp.constructionPlanes.createInput(); pi.setByOffset(comp.yZConstructionPlane, V(-x_mm)); pl = comp.constructionPlanes.add(pi)
    pl.name = name; pl.isLightBulbOn = False
    return pl


# ---------------------------------------------------------------- edge pickers
def _is_z_line(e):
    if e.geometry.curveType != adsk.core.Curve3DTypes.Line3DCurveType: return False
    s, t = e.startVertex.geometry, e.endVertex.geometry
    return abs(s.x - t.x) < 1e-6 and abs(s.y - t.y) < 1e-6


def z_edges_at(comp, pts, tol=0.05):
    out = {}
    for b in comp.bRepBodies:
        for e in b.edges:
            if not _is_z_line(e): continue
            s = e.startVertex.geometry
            for i, (x, y) in enumerate(pts):
                if abs(s.x / MM - x) < tol and abs(s.y / MM - y) < tol: out.setdefault(i, []).append(e)
    return out


def fillet(comp, groups, name):
    """groups: list of (radius_mm, [edges])."""
    fs = comp.features.filletFeatures; inp = fs.createInput()
    for r, edges in groups:
        col = adsk.core.ObjectCollection.create()
        for e in edges: col.add(e)
        try: inp.edgeSetInputs.addConstantRadiusEdgeSet(col, V(r), True)
        except Exception: inp.addConstantRadiusEdgeSet(col, V(r), True)
    try: inp.isRollingBallCorner = True
    except Exception: pass
    ft = fs.add(inp); ft.name = name
    return ft


def chamfer(comp, edges, dist_mm, name):
    cf = comp.features.chamferFeatures; col = adsk.core.ObjectCollection.create()
    for e in edges: col.add(e)
    inp = cf.createInput2(); inp.chamferEdgeSets.addEqualDistanceChamferEdgeSet(col, V(dist_mm), True)
    ft = cf.add(inp); ft.name = name
    return ft


def outer_face(comp, axis, coord_mm, sign):
    """Largest planar face whose normal is sign*axis and which lies at coord_mm along that axis."""
    best = None
    for b in comp.bRepBodies:
        for f in b.faces:
            if f.geometry.surfaceType != adsk.core.SurfaceTypes.PlaneSurfaceType: continue
            ok, n = f.evaluator.getNormalAtPoint(f.pointOnFace)
            nv = (n.x, n.y, n.z)[axis]
            if abs(nv - sign) > 1e-4: continue
            c = (f.pointOnFace.x, f.pointOnFace.y, f.pointOnFace.z)[axis] / MM
            if abs(c - coord_mm) > 0.02: continue
            if best is None or f.area > best.area: best = f
    return best


def loop_edges(face, min_size=6.0, keep_circle_r=()):
    """Edges of the face's outer loop plus every inner loop that is a window (both sides >= min_size) or a circle of a listed radius."""
    out = []
    for lp in face.loops:
        edges = [lp.edges.item(i) for i in range(lp.edges.count)]
        if lp.isOuter: out += edges; continue
        if len(edges) == 1 and edges[0].geometry.curveType == adsk.core.Curve3DTypes.Circle3DCurveType:
            r = edges[0].geometry.radius / MM
            if any(abs(r - k) < 0.05 for k in keep_circle_r): out += edges
            continue
        bb = None
        for e in edges:
            if bb is None: bb = e.boundingBox.copy()
            else: bb.combine(e.boundingBox)
        dims = sorted([(bb.maxPoint.x - bb.minPoint.x) / MM, (bb.maxPoint.y - bb.minPoint.y) / MM, (bb.maxPoint.z - bb.minPoint.z) / MM])
        if dims[1] >= min_size: out += edges
    return out


# ---------------------------------------------------------------- appearances inside a part document
def paint(design, comp, key):
    name = 'G17 ' + key
    ap = design.appearances.itemByName(name)
    if ap is None:
        base = None
        for lib in G.app().materialLibraries:
            if 'Appearance' not in lib.name: continue
            for cand in ('Plastic - Matte (White)', 'ABS (White)', 'Plastic - Glossy (White)'):
                base = lib.appearances.itemByName(cand)
                if base: break
            if base: break
        ap = design.appearances.addByCopy(base, name)
        r, g, b = COLORS[key]
        for pr in ap.appearanceProperties:
            cp = adsk.core.ColorProperty.cast(pr)
            if cp and cp.name in ('Color', 'Diffuse Color', 'color'): cp.value = adsk.core.Color.create(r, g, b, 255)
    for b in comp.bRepBodies:
        b.appearance = ap
        for f in b.faces:
            if f.appearance is not None and f.appearance.name.startswith('G17 ') and f.appearance.name != name:
                f.appearance = ap
    return name


# ---------------------------------------------------------------- side plates P16 / P17 (part x = car X, part y = car Z, plate z 0..3)
def plate(design, comp, side):
    body = comp.bRepBodies.item(0); rep = {}
    # 1. fill: old windows, the vestigial slot, the unused hood-lug hole, the old e-deck front slot
    sk = sketch_xy(comp, 'Rev G fill old windows')
    for (x0, z0, x1, z1) in ST.OLD_WINDOWS: G.Part.rrect(sk, x0, z0, x1, z1, 4.0)
    if side == 'L': G.Part.rrect(sk, *ST.USB_SLOT, 1.2)
    G.Part.circle(sk, 128.0, 46.0, 1.6)
    G.Part.rect(sk, 118.0, 11.5, 134.0, 13.5)
    extrude(comp, sk, adsk.fusion.FeatureOperations.JoinFeatureOperation, 'Rev G fill old windows', dist_mm=3.0, body=body)
    # 2. wedge nose: everything above the line (112, 50) -> (143, 36)
    k = (ST.WEDGE_Z1 - 50.0) / (143.0 - ST.WEDGE_X0)
    zl = lambda x: 50.0 + k * (x - ST.WEDGE_X0)
    sk = sketch_xy(comp, 'Rev G wedge nose')
    G.Part.poly(sk, [(108.0, zl(108.0)), (146.0, zl(146.0)), (146.0, 55.0), (108.0, 55.0)])
    extrude(comp, sk, adsk.fusion.FeatureOperations.CutFeatureOperation, 'Rev G wedge nose', all_sym=True, body=body)
    # 3. windows, ports and slot clearances
    sk = sketch_xy(comp, 'Rev G windows')
    for _, poly in ST.windows(side): rpoly(sk, poly, ST.R_WIN)
    if side == 'L':
        rpoly(sk, ST.usb_window(), ST.R_WIN)
        G.Part.circle(sk, ST.DC_PORT[0][0], ST.DC_PORT[0][1], ST.DC_PORT[1])
    c = 0.15
    for (x0, z0, x1, z1) in ST.FLOOR_SLOTS + ST.EDECK_SLOTS_G: G.Part.rect(sk, x0 - c, z0 - c, x1 + c, z1 + c)
    extrude(comp, sk, adsk.fusion.FeatureOperations.CutFeatureOperation, 'Rev G windows', all_sym=True, body=body)
    # 4. outline radii
    found = z_edges_at(comp, ST.NEW_OUTLINE)
    missing = [ST.NEW_OUTLINE[i] for i in range(len(ST.NEW_OUTLINE)) if i not in found]
    if missing: raise RuntimeError('outline corners not found: %s' % missing)
    groups = {}
    for i, edges in found.items(): groups.setdefault(ST.OUTLINE_R[i], []).extend(edges)
    fillet(comp, sorted(groups.items()), 'Rev G outline radii')
    # 5. 0.8 mm chamfer on the outer face: outline, windows, ports
    zo, sgn = (0.0, -1.0) if side == 'L' else (3.0, 1.0)
    face = outer_face(comp, 2, zo, sgn)
    edges = loop_edges(face, 6.0, keep_circle_r=(ST.DC_PORT[1],))
    chamfer(comp, edges, 0.8, 'Rev G edge chamfer 0.8')
    rep['chamfer_edges'] = len(edges)
    rep['paint'] = paint(design, comp, 'graphite')
    return rep


# ---------------------------------------------------------------- P20 electronics deck: front tabs X 118-134 -> 96-108
def edeck(design, comp):
    body = comp.bRepBodies.item(0)
    sk = sketch_xy(comp, 'Rev G remove old front tabs')
    G.Part.rect(sk, 117.9, H, 134.1, H + 3.3); G.Part.rect(sk, 117.9, -H - 3.3, 134.1, -H)
    extrude(comp, sk, adsk.fusion.FeatureOperations.CutFeatureOperation, 'Rev G remove old front tabs', all_sym=True, body=body)
    sk = sketch_xy(comp, 'Rev G front tabs X96-108')
    G.Part.rect(sk, 96.0, H - 0.5, 108.0, H + 3.0); G.Part.rect(sk, 96.0, -H - 3.0, 108.0, -H + 0.5)
    extrude(comp, sk, adsk.fusion.FeatureOperations.JoinFeatureOperation, 'Rev G front tabs X96-108', dist_mm=2.0, start_mm=11.5, body=body)
    return {'paint': paint(design, comp, 'graphite')}


# ---------------------------------------------------------------- P21 top deck (assembly frame, plate Z 50..52)
def topdeck(design, comp):
    body = comp.bRepBodies.item(0)
    sk = sketch_xy(comp, 'Rev G fill old deck windows')
    G.Part.rrect(sk, -38, -28, 0, 28, 4.0); G.Part.rrect(sk, 88, -30, 108, 30, 4.0)
    extrude(comp, sk, adsk.fusion.FeatureOperations.JoinFeatureOperation, 'Rev G fill old deck windows', dist_mm=2.0, start_mm=50.0, body=body)
    sk = sketch_xy(comp, 'Rev G deck windows')
    rpoly(sk, [(-38, -28), (0, -28), (0, 28), (-38, 28)], 10.0)            # cam window, soft corners
    stadium(sk, 98.0, 0.0, 60.0, 20.0, horizontal=False)                   # shield window as a stadium slot
    extrude(comp, sk, adsk.fusion.FeatureOperations.CutFeatureOperation, 'Rev G deck windows', dist_mm=2.2, start_mm=49.9, body=body)
    corners = [(-46.0, H + 3), (-46.0, -H - 3), (112.0, H + 3), (112.0, -H - 3)]
    found = z_edges_at(comp, corners)
    if len(found) != 4: raise RuntimeError('deck corners found: %s' % sorted(found))
    fillet(comp, [(3.0, found[0] + found[1]), (8.0, found[2] + found[3])], 'Rev G deck corners')
    face = outer_face(comp, 2, 52.0, 1.0)
    edges = loop_edges(face, 6.0)
    chamfer(comp, edges, 0.6, 'Rev G deck chamfer 0.6')
    return {'chamfer_edges': len(edges), 'paint': paint(design, comp, 'graphite')}


# ---------------------------------------------------------------- P26 clamp ring: blend the four screw bosses, chamfer the top
def ring(design, comp):
    cx, cy = 45.0, 0.0
    junction = []
    for b in comp.bRepBodies:
        for e in b.edges:
            if not _is_z_line(e): continue
            s = e.startVertex.geometry
            if abs(math.hypot(s.x / MM - cx, s.y / MM - cy) - 41.0) < 0.05: junction.append(e)
    if len(junction) != 8: raise RuntimeError('ring boss junction edges: %d' % len(junction))
    fillet(comp, [(3.0, junction)], 'Rev G ring boss blends')
    face = outer_face(comp, 2, 57.5, 1.0)
    edges = [face.loops.item(i).edges.item(j) for i in range(face.loops.count) for j in range(face.loops.item(i).edges.count)]
    chamfer(comp, edges, 0.6, 'Rev G ring chamfer 0.6')
    return {'junction_edges': len(junction), 'chamfer_edges': len(edges), 'paint': paint(design, comp, 'orange')}


# ---------------------------------------------------------------- P23 nose: front fascia up to Z 30 with a grille
FASCIA_Z1 = 30.0
GRILLE = [(18.0, 64.0), (22.3, 64.0), (26.6, 56.0)]      # (z centre, length) of 2.6 mm stadium slots

def nose(design, comp):
    body = comp.bRepBodies.item(0)
    pl = plane_x(comp, 143.0, 'Rev G fascia plane X143')
    sk = comp.sketches.add(pl); sk.name = 'Rev G fascia'
    q = lambda yz: sk.modelToSketchSpace(adsk.core.Point3D.create(143.0 * MM, yz[0] * MM, yz[1] * MM))
    L = sk.sketchCurves.sketchLines
    corners = [(-H - 3, 13.4), (H + 3, 13.4), (H + 3, FASCIA_Z1), (-H - 3, FASCIA_Z1)]
    for i in range(4): L.addByTwoPoints(q(corners[i]), q(corners[(i + 1) % 4]))
    ft = extrude(comp, sk, adsk.fusion.FeatureOperations.JoinFeatureOperation, 'Rev G fascia', dist_mm=2.4, body=body)
    if abs(ft.bodies.item(0).boundingBox.maxPoint.x / MM - 145.4) > 0.05:          # extruded the wrong way: flip
        ft.deleteMe(); inp = None
        ef = comp.features.extrudeFeatures; profs = adsk.core.ObjectCollection.create(); profs.add(sk.profiles.item(0))
        inp = ef.createInput(profs, adsk.fusion.FeatureOperations.JoinFeatureOperation); inp.setDistanceExtent(False, V(-2.4)); inp.participantBodies = [body]
        ft = ef.add(inp); ft.name = 'Rev G fascia'
    sk = comp.sketches.add(pl); sk.name = 'Rev G grille'
    q = lambda yz: sk.modelToSketchSpace(adsk.core.Point3D.create(143.0 * MM, yz[0] * MM, yz[1] * MM))
    for (zc, ln) in GRILLE:
        pts = [(-ln / 2, zc - 1.3), (ln / 2, zc - 1.3), (ln / 2, zc + 1.3), (-ln / 2, zc + 1.3)]
        rpoly(sk, pts, 1.299, to_sketch=q)
    ft = extrude(comp, sk, adsk.fusion.FeatureOperations.CutFeatureOperation, 'Rev G grille', dist_mm=2.6, start_mm=-0.1, body=body)
    found = z_edges_at(comp, [(145.4, H + 3), (145.4, -H - 3)])
    if len(found) == 2: fillet(comp, [(2.0, found[0] + found[1])], 'Rev G fascia corners')
    face = outer_face(comp, 0, 145.4, 1.0)
    edges = loop_edges(face, 2.0)
    chamfer(comp, edges, 0.6, 'Rev G fascia chamfer 0.6')
    return {'chamfer_edges': len(edges), 'paint': paint(design, comp, 'orange')}


# ---------------------------------------------------------------- P15 servo bridge: rounded rear opening, chamfer, IR pilots
IR_PILOTS = [(-7.0, 37.9), (-7.0, 48.3)]                  # (Y, Z) of the IR module's two 1.9 mm holes (kit CAD)

def bridge(design, comp):
    body = comp.bRepBodies.item(0)
    op = []
    for e in body.edges:
        if e.geometry.curveType != adsk.core.Curve3DTypes.Line3DCurveType: continue
        s, t = e.startVertex.geometry, e.endVertex.geometry
        if abs(s.y - t.y) > 1e-6 or abs(s.z - t.z) > 1e-6: continue              # parallel to X
        if abs(abs(s.y / MM) - 36.65) < 0.05 and (abs(s.z / MM - 9.0) < 0.05 or abs(s.z / MM - 35.0) < 0.05) and min(s.x, t.x) / MM < -45.9:
            op.append(e)
    if len(op) != 4: raise RuntimeError('rear opening edges: %d' % len(op))
    fillet(comp, [(5.0, op)], 'Rev G rear opening radii')
    pl = plane_x(comp, -46.0, 'Rev G IR plane X-46')
    sk = comp.sketches.add(pl); sk.name = 'Rev G IR receiver pilots'
    for (y, z) in IR_PILOTS: sk.sketchCurves.sketchCircles.addByCenterRadius(sk.modelToSketchSpace(adsk.core.Point3D.create(-46.0 * MM, y * MM, z * MM)), 0.7 * MM)
    ef = comp.features.extrudeFeatures; profs = adsk.core.ObjectCollection.create()
    for p in sk.profiles: profs.add(p)
    inp = ef.createInput(profs, adsk.fusion.FeatureOperations.CutFeatureOperation); inp.setDistanceExtent(False, V(5.0)); inp.participantBodies = [body]
    ft = ef.add(inp); ft.name = 'Rev G IR receiver pilots'
    face = outer_face(comp, 0, -46.0, -1.0)
    edges = loop_edges(face, 6.0)
    chamfer(comp, edges, 0.8, 'Rev G rear chamfer 0.8')
    return {'chamfer_edges': len(edges), 'paint': paint(design, comp, 'graphite')}


def repaint(key):
    return lambda design, comp: {'paint': paint(design, comp, key)}


EDITS = {
    'P16': (lambda d, c: plate(d, c, 'L'), 'wedge nose, leaned windows, USB/DC ports, slot clearance, radii, chamfers, graphite'),
    'P17': (lambda d, c: plate(d, c, 'R'), 'wedge nose, leaned windows, slot clearance, radii, chamfers, graphite'),
    'P20': (edeck, 'front tabs moved to X 96-108, graphite'),
    'P21': (topdeck, 'soft deck windows, corner radii, chamfer, graphite'),
    'P26': (ring, 'boss blends, chamfer, orange'),
    'P23': (nose, 'front fascia to Z 30 with grille, chamfer, orange'),
    'P15': (bridge, 'rounded rear opening, IR receiver pilots, chamfer, graphite'),
    'P18': (repaint('graphite'), 'graphite'), 'P19': (repaint('graphite'), 'graphite'), 'P24': (repaint('graphite'), 'graphite'),
    'P22': (repaint('rubber'), 'dark TPU'),
}


def edit(prefix, save=True):
    """Open the part document, apply its Rev G edit, report health and volume, save (unless save=False or unhealthy), close."""
    fn, what = EDITS[prefix]
    app = G.app(); prev = app.activeDocument; f = F.part_file(prefix)
    busy = [u.displayName for u in f.inUseBy if u.displayName != app.currentUser.displayName]
    if busy: return {'file': f.name, 'skipped': 'open by ' + ', '.join(busy)}
    doc = app.documents.open(f, True); rep = {'file': f.name, 'v_before': f.versionNumber, 'saved': False}
    try:
        d = adsk.fusion.Design.cast(doc.products.itemByProductType('DesignProductType')); comp = d.rootComponent
        vol0 = sum(b.volume for b in comp.bRepBodies)
        rep.update(fn(d, comp) or {})
        tl = d.timeline
        rep['unhealthy'] = [tl.item(i).name for i in range(tl.count) if tl.item(i).healthState != adsk.fusion.FeatureHealthStates.HealthyFeatureHealthState]
        rep['bodies'] = comp.bRepBodies.count
        rep['vol_mm3'] = [round(vol0 * 1000, 1), round(sum(b.volume for b in comp.bRepBodies) * 1000, 1)]
        if save and not rep['unhealthy'] and rep['bodies'] == 1:
            doc.save('Rev G: ' + what); rep['saved'] = True
            rep['v_after'] = G.app().data.findFileById(f.id).versionNumber
    finally:
        doc.close(False)
        try: prev.activate()
        except Exception: pass
    return rep


def shots(prefix='after_', show=('P15', 'P16', 'P17', 'P18', 'P19', 'P21', 'P22', 'P23', 'P26'), out=os.path.join(HERE, 'out', 'review', '')):
    """Screenshots of the active assembly from eight views with every structure part visible; visibility and camera restored."""
    app = G.app(); des = G.des(); root = des.rootComponent; vp = app.activeViewport; cam0 = vp.camera
    saved = {o.name: o.isLightBulbOn for o in root.occurrences}; jf = root.isJointsFolderLightBulbOn; done = []
    try:
        for o in root.occurrences:
            if o.name[:3] in show: o.isLightBulbOn = True
        root.isJointsFolderLightBulbOn = False
        T = adsk.core.Point3D.create(4.5, 0.0, 1.0)
        views = {'iso_front_left': ((1.0, 0.9, 0.75), True), 'iso_rear_right': ((-1.0, -0.9, 0.75), True), 'iso_front_right': ((1.0, -0.9, 0.6), True),
                 'side_left': ((0.0, 1.0, 0.0), False), 'side_right': ((0.0, -1.0, 0.0), False), 'top': ((0.0, 0.0, 1.0), False),
                 'front': ((1.0, 0.0, 0.0), False), 'rear': ((-1.0, 0.0, 0.0), False)}
        for name, (dv, persp) in views.items():
            n = math.sqrt(sum(c * c for c in dv)); D = 60.0
            cam = vp.camera
            cam.cameraType = adsk.core.CameraTypes.PerspectiveCameraType if persp else adsk.core.CameraTypes.OrthographicCameraType
            cam.target = T; cam.eye = adsk.core.Point3D.create(T.x + D * dv[0] / n, T.y + D * dv[1] / n, T.z + D * dv[2] / n)
            cam.upVector = adsk.core.Vector3D.create(1, 0, 0) if name == 'top' else adsk.core.Vector3D.create(0, 0, 1)
            cam.isSmoothTransition = False; cam.isFitView = True
            vp.camera = cam; vp.fit(); vp.refresh(); adsk.doEvents()
            vp.saveAsImageFile(out + prefix + name + '.png', 1600, 1000); done.append(name)
    finally:
        for o in root.occurrences:
            if o.name in saved and o.isLightBulbOn != saved[o.name]: o.isLightBulbOn = saved[o.name]
        root.isJointsFolderLightBulbOn = jf
        cam0.isSmoothTransition = False; vp.camera = cam0; vp.refresh()
    return done


# ---------------------------------------------------------------- page renders (design/img/cad_*.png -> .jpg with sips)
BOARDS = ('controller_board_complete', 'Sensor_Shield_v5_0', 'L298N Driver', 'battery_box')
TOPSET = ('P21', 'P22', 'P26', 'REF')
RENDERS = [  # name, view direction (eye - target), perspective, hide (name prefixes; 'wheelL' = the wheel on +Y), show REF payload
    ('cad_01_iso_front_left', (1.0, 0.9, 0.75), True, (), False),
    ('cad_02_iso_rear_right', (-1.0, -0.9, 0.75), True, (), False),
    ('cad_03_iso_rear_left', (-1.0, 0.9, 0.75), True, (), False),
    ('cad_04_side_left', (0.0, 1.0, 0.0), False, (), False),
    ('cad_05_top', (0.0, 0.0, 1.0), False, (), False),
    ('cad_06_front', (1.0, 0.0, 0.0), False, (), False),
    ('cad_07_underside', (0.8, 0.9, -0.7), True, (), False),
    ('cad_08_internal_front_left', (1.0, 0.9, 0.75), True, TOPSET + ('P20', 'P16', 'wheelL') + BOARDS, False),
    ('cad_09_internal_rear_left', (-1.0, 0.8, 0.9), True, TOPSET + ('P16', 'wheelL'), False),
    ('cad_10_gearbox_top', (0.0, 0.0, 1.0), False, TOPSET + ('P20', 'P23') + BOARDS, False),
    ('cad_11_side_left_no_plate', (0.0, 1.0, 0.0), False, ('P16', 'wheelL', 'REF'), False),
    ('cad_12_side_left_no_wheel', (0.0, 1.0, 0.0), False, ('wheelL', 'REF'), False),
    ('cad_13_payload_1kg_iso', (1.0, 0.9, 0.55), True, (), True),
    ('cad_14_payload_1kg_side', (0.0, 1.0, 0.0), False, (), True),
]


def renders(out=os.path.join(HERE, 'out', ''), only=None, w=1600, h=1040):
    app = G.app(); des = G.des(); root = des.rootComponent; vp = app.activeViewport; cam0 = vp.camera
    saved = {o.name: o.isLightBulbOn for o in root.occurrences}; jf = root.isJointsFolderLightBulbOn; done = []
    wheels = [o for o in root.occurrences if o.name.startswith('wheel_tire_asm')]
    def ymid(o):
        bb = None
        for b in o.bRepBodies:
            if bb is None: bb = b.boundingBox.copy()
            else: bb.combine(b.boundingBox)
        return (bb.minPoint.y + bb.maxPoint.y) / 2
    wheelL = max(wheels, key=ymid).name if wheels else None
    try:
        root.isJointsFolderLightBulbOn = False
        for (name, dv, persp, hide, payload) in RENDERS:
            if only and name not in only: continue
            for o in root.occurrences:
                vis = True
                if o.name.startswith('REF'): vis = payload
                if any(o.name.startswith(p) for p in hide if p != 'wheelL'): vis = False
                if 'wheelL' in hide and o.name == wheelL: vis = False
                if o.isLightBulbOn != vis: o.isLightBulbOn = vis
            T = adsk.core.Point3D.create(4.5, 0.0, 1.0 if not payload else 3.0)
            n = math.sqrt(sum(c * c for c in dv)); D = 60.0
            cam = vp.camera
            cam.cameraType = adsk.core.CameraTypes.PerspectiveCameraType if persp else adsk.core.CameraTypes.OrthographicCameraType
            cam.target = T; cam.eye = adsk.core.Point3D.create(T.x + D * dv[0] / n, T.y + D * dv[1] / n, T.z + D * dv[2] / n)
            cam.upVector = adsk.core.Vector3D.create(1, 0, 0) if dv == (0.0, 0.0, 1.0) else adsk.core.Vector3D.create(0, 0, 1)
            cam.isSmoothTransition = False; cam.isFitView = True
            vp.camera = cam; vp.fit(); vp.refresh(); adsk.doEvents()
            vp.saveAsImageFile(out + name + '.png', w, h); done.append(name)
    finally:
        for o in root.occurrences:
            if o.name in saved and o.isLightBulbOn != saved[o.name]: o.isLightBulbOn = saved[o.name]
        root.isJointsFolderLightBulbOn = jf
        cam0.isSmoothTransition = False; vp.camera = cam0; vp.refresh()
    return done

# ---------------------------------------------------------------- P12 cam: horn pilots Ø1.5 -> Ø1.0 (the SG90 horn's arm holes are Ø1.2, so the screws are M1.2)
def cam_pilots(design, comp):
    sk = comp.sketches.itemByName('horn screw pilots')
    if sk is None: raise RuntimeError('no sketch "horn screw pilots"')
    circles = [sk.sketchCurves.sketchCircles.item(i) for i in range(sk.sketchCurves.sketchCircles.count)]
    if len(circles) != 2: raise RuntimeError('pilot circles: %d' % len(circles))
    before = [round(c.radius * 20, 3) for c in circles]
    for c in circles: c.radius = 0.5 * MM
    design.computeAll()
    holes = []
    for b in comp.bRepBodies:
        for f in b.faces:
            g = f.geometry
            if g.surfaceType == adsk.core.SurfaceTypes.CylinderSurfaceType and g.radius / MM < 1.0:
                bb = f.boundingBox
                holes.append((round(g.radius * 20, 3), round((bb.minPoint.x + bb.maxPoint.x) * 5, 2), round((bb.minPoint.y + bb.maxPoint.y) * 5, 2), round(bb.minPoint.z * 10, 2), round(bb.maxPoint.z * 10, 2)))
    return {'diameters_before': before, 'pilot_holes_after': holes}

EDITS['P12'] = (cam_pilots, 'horn screw pilots 1.5 -> 1.0 mm for M1.2 x 4 self-tapping screws (horn arm holes are 1.2)')

"""G17 T1 TPU roof: part builders for Fusion (run through the Fusion MCP).

Every part is modelled directly in car coordinates (X forward, Y = car left, Z up, origin on the rear-axle axis),
saved as its own document in ME371_GroupProject / Final Project / TPU T1, and inserted into
"G17 T1 TPU Racer Assembly" with an identity transform. Team files are never edited.

Load path: weight -> PLA cap (T32) -> TPU pedestal (T31) -> strike beam (T30) end walls -> top deck edge
-> side plates -> rear skid shoes / front rollers -> ground.
"""
import adsk.core, adsk.fusion, math, os

HERE = os.path.dirname(os.path.abspath(__file__))
SRC_DIRS = (os.path.join(HERE, '..', 'analysis', 'drivetrain'), HERE)     # styling.py, g17lib.py

MM = 0.1
V = lambda mm: adsk.core.ValueInput.createByReal(mm * MM)
P = lambda x, y, z=0.0: adsk.core.Point3D.create(x * MM, y * MM, z * MM)
NEW = adsk.fusion.FeatureOperations.NewBodyFeatureOperation
JOIN = adsk.fusion.FeatureOperations.JoinFeatureOperation
CUT = adsk.fusion.FeatureOperations.CutFeatureOperation

PROJECT, PARENT, FOLDER = 'ME371_GroupProject', 'Final Project', 'TPU T1'
ASM_ID = 'urn:adsk.wipprod:dm.lineage:YOUR_FILE_ID'

Z_DECK = 52.0                 # top-deck top surface
C = (45.0, 0.0)               # pedestal / impact centre (Rev G pad centre)

# ---- strike beam T30 (z values relative to the deck top)
B = dict(x0=4.0, x1=86.0, y_end=46.65, y_wall=43.65, relief=1.0, ramp=8.0, end_plate=9.0, t_bot=3.0, h_top=18.0, t_top=3.5,
         webs=((15.0, 3.0), (35.0, 3.5), (55.0, 3.5), (75.0, 3.0)), strip_w=14.0, strip_end_w=12.0,
         flange_y=46.65, rim_r=(39.0, 40.5), rim_h=1.5, rim_lead=0.5, bed_chamfer=0.4,
         bosses=((14.6, 30.4), (75.4, 30.4), (14.6, -30.4), (75.4, -30.4)), boss_d=8.0, pilot_d=2.6, fillet=1.0, boss_fillet=2.5, boss_roots=(1.5, 0.5, 2.0), strip_corner=3.0,
         sharp_roots=dict(gusset=2.0, rim_outer=0.4, rim_inner=0.5, pilot=0.5, ramp_kink=3.0),   # rim_outer: the rim's outer root stays inside the 0.5 mm land to the flange edge
         outer_edges=dict(corner=3.0, rim_top=0.5, top_y=(1.5, 1.0, 0.8), top_x=(0.4, 0.3), gusset=(1.0, 0.8, 0.5), strip_top=(0.8, 0.5), strip_under=(0.5, 0.3)),
         gussets=True, lugs_x=None, lug=dict(out=7.0, w=12.0, t=3.0, slot=(6.0, 2.4)))
# lugs_x=(25.0, 65.0) gives the four payload tie lugs of beam v3/v4 (dropped in v5: the cap cup holds the payload and the
# 7 mm lug overhangs needed print support)
# ---- pedestal T31 (TPU) and cap T32 (PLA)
PED = dict(d=78.0, h=9.5, peg_d=5.0, peg_h=2.0, peg_r=31.0, bed_chamfer=0.6)   # the chamfer clears the R0.5 root of the beam rim and any elephant foot
# v2 (review 1): Ø70 x 9.8 -> Ø78 x 9.5. 9.5 leaves room for +0.3 mm print growth under the 10 mm cushion rule; Ø78 puts
# 24 % more lattice under the cap (45.2 cm3 < 50), so the 3 kg drop needs 0.26 instead of 0.33 MPa mean stress and a
# lower-density lattice that densifies later. The rim ID equals the pedestal OD, so the TPU is a light push fit.
CAP = dict(d=80.0, t=11.0, hole_d=5.0, hole_depth=2.5, edges=(0.4, 1.0),   # hole_d = TPU dowel hole (grip)
           cup=None,                                      # v5 and before: (55, 65, 3) rim ID, OD, height with cup_fillets, cup_notch, cup_saddle; a weight landing partly on the rim bears on a thin crescent
           stop=None,                                     # v6: crescent rear stop 2.5 proud (r 34.5-37.5); a face wider than about 69 mm would land on it first, and nothing may break off
           groove=dict(R=26.3, d=3.0, fillet=3.0, x_end=19.6, corner=3.0, wall_root=0.8, wall_top=1.0, exit=1.0),   # cradle along the car for the lying 1 kg (radius 26.075), nothing above the top plane: its end wall at x_end stops the weight's base
           dowel=dict(hole_d=5.1, hole_depth=3.0, d=5.0, L=5.0, chamfer=0.4, angles=(60.0, 180.0, 300.0)))   # loose PLA dowels instead of integral pins
# (integral pins on the underside made the cap unprintable without a full Ø80 support raft; with blind holes the
#  cap prints cup-up straight on the bed and three printed Ø5 x 5 dowels press into it)
RING = dict(od=83.0, id_band=79.0, id_lip=76.0, band_h=7.0, lip_h=2.0)


def app():
    return adsk.core.Application.get()


def folder():
    proj = [p for p in app().data.dataProjects if p.name == PROJECT][0]
    fp = [f for f in proj.rootFolder.dataFolders if f.name == PARENT][0]
    return [f for f in fp.dataFolders if f.name == FOLDER][0]


def material(des, kind):
    """PLA: course 25 % grid values. TPU 95A: density only (lattice behaviour comes from tests)."""
    name = 'PLA (G17, 25% grid)' if kind == 'PLA' else 'TPU 95A (G17)'
    m = des.materials.itemByName(name)
    if m:
        return m
    lib = [l for l in app().materialLibraries if l.name == 'Fusion Material Library'][0]
    if kind == 'PLA':
        src = [x for x in lib.materials if x.name.startswith('ABS')][0]
        vals = {'structural_Density': 1240.0, 'structural_Young_modulus': 2760000.0, 'structural_Poisson_ratio': 0.36,
                'structural_Minimum_yield_stress': 28100.0, 'structural_Minimum_tensile_strength': 29700.0}
    else:
        src = [x for x in lib.materials if 'Rubber' in x.name][0]
        vals = {'structural_Density': 1210.0}
    m = des.materials.addByCopy(src, name)
    for i in range(m.materialProperties.count):
        p = m.materialProperties.item(i)
        for k, v in vals.items():
            if p.id.startswith(k):
                p.value = v
    return m


def new_doc():
    doc = app().documents.add(adsk.core.DocumentTypes.FusionDesignDocumentType)
    des = adsk.fusion.Design.cast(app().activeProduct)
    des.designType = adsk.fusion.DesignTypes.ParametricDesignType
    return doc, des, des.rootComponent


def plane(root, z):
    pi = root.constructionPlanes.createInput()
    pi.setByOffset(root.xYConstructionPlane, V(z))
    pl = root.constructionPlanes.add(pi)
    pl.isLightBulbOn = False
    return pl


def sketch(root, z, name):
    sk = root.sketches.add(plane(root, z) if abs(z) > 1e-9 else root.xYConstructionPlane)
    sk.name = name
    return sk


def rect(sk, x0, y0, x1, y1):
    sk.sketchCurves.sketchLines.addTwoPointRectangle(P(x0, y0), P(x1, y1))


def poly(sk, pts):
    L = sk.sketchCurves.sketchLines
    for k in range(len(pts)):
        L.addByTwoPoints(P(*pts[k]), P(*pts[(k + 1) % len(pts)]))


def circle(sk, x, y, d):
    return sk.sketchCurves.sketchCircles.addByCenterRadius(P(x, y), d / 2 * MM)


def extrude(root, sk, dist, op, body=None, name='', profiles=None):
    ef = root.features.extrudeFeatures
    coll = adsk.core.ObjectCollection.create()
    profs = profiles if profiles is not None else [sk.profiles.item(i) for i in range(sk.profiles.count)]
    for p in profs:
        coll.add(p)
    inp = ef.createInput(coll, op)
    inp.setDistanceExtent(False, V(dist))
    if body is not None:
        inp.participantBodies = [body]
    f = ef.add(inp)
    f.name = name
    return f


def join_all(root, name):
    bodies = [root.bRepBodies.item(i) for i in range(root.bRepBodies.count)]
    if len(bodies) > 1:
        coll = adsk.core.ObjectCollection.create()
        for b in bodies[1:]:
            coll.add(b)
        ci = root.features.combineFeatures.createInput(bodies[0], coll)
        ci.operation = JOIN
        root.features.combineFeatures.add(ci).name = name
    return root.bRepBodies.item(0)


def save_new(doc, name, desc):
    ex = files_named(name)
    if ex:
        raise RuntimeError('%s already exists in %s; delete or rename it first' % (name, FOLDER))
    doc.saveAs(name, folder(), desc, '')


def export_step(path):
    """STEP of the active part document (for the external FEA)."""
    des = adsk.fusion.Design.cast(app().activeProduct)
    em = des.exportManager
    return em.execute(em.createSTEPExportOptions(path, des.rootComponent))


FILE_IDS = {   # Fusion cloud file ids (removed here: put in the ids of your own copies); were the lineage ids of our TPU T1 files (the data-panel listing sometimes fails with InternalValidationError)
    'T16 Side plate L T1': 'urn:adsk.wipprod:dm.lineage:YOUR_FILE_ID',
    'T17 Side plate R T1': 'urn:adsk.wipprod:dm.lineage:YOUR_FILE_ID',
    'T30 Strike beam L': 'urn:adsk.wipprod:dm.lineage:YOUR_FILE_ID',
    'T31 TPU pedestal D70': 'urn:adsk.wipprod:dm.lineage:YOUR_FILE_ID',
    'T31 TPU pedestal D78x9.5': 'urn:adsk.wipprod:dm.lineage:YOUR_FILE_ID',
    'T32 Strike cap D80': 'urn:adsk.wipprod:dm.lineage:YOUR_FILE_ID',
    'T37 Cap dowel D5x5': 'urn:adsk.wipprod:dm.lineage:YOUR_FILE_ID',
    'T24b Front roller D30 623ZZ': 'urn:adsk.wipprod:dm.lineage:YOUR_FILE_ID',
}


def files_named(name):
    if name in FILE_IDS:
        return [FILE_IDS[name]]
    f = folder()
    out = []
    for i in range(f.dataFiles.count):
        try:
            d = f.dataFiles.item(i)
        except RuntimeError:
            continue
        if d.name == name:
            out.append(d.id)
    return out


def drop_file(name):
    """Close and delete one of our own TPU T1 files (used while iterating)."""
    for d in list(app().documents):
        if d.dataFile and d.dataFile.name == name and d.dataFile.parentFolder.name == FOLDER:
            d.close(False)
    for i in files_named(name):
        app().data.findFileById(i).deleteMe()


def hide_sketches(root):
    for i in range(root.sketches.count):
        root.sketches.item(i).isVisible = False


def report(body):
    pp = body.physicalProperties
    bb = body.boundingBox
    return dict(volume_cm3=round(body.volume, 3), solid_mass_g=round(pp.mass * 1000, 2),
                bbox=[round(v / MM, 2) for v in (bb.minPoint.x, bb.minPoint.y, bb.minPoint.z, bb.maxPoint.x, bb.maxPoint.y, bb.maxPoint.z)])


def convex_edges(body, min_angle=10.0):
    """Sharp outside edges of a body."""
    cc = {e.tempId for e in concave_edges(body, min_angle)}
    out = []
    for e in body.edges:
        fs = e.faces
        if fs.count < 2:                                  # the seam of a closed face
            continue
        ev = e.evaluator
        _, s0, s1 = ev.getParameterExtents()
        _, p = ev.getPointAtParameter(0.5 * (s0 + s1))
        _, n1 = fs.item(0).evaluator.getNormalAtPoint(p)
        _, n2 = fs.item(1).evaluator.getNormalAtPoint(p)
        if math.degrees(math.acos(max(-1.0, min(1.0, n1.dotProduct(n2))))) >= min_angle and e.tempId not in cc:
            out.append(e)
    return out


def concave_edges(body, min_angle=10.0):
    """Sharp re-entrant edges of a body, found from the geometry, so that a fillet step cannot quietly select nothing."""
    out = []
    inside = adsk.fusion.PointContainment.PointInsidePointContainment
    for e in body.edges:
        fs = e.faces
        if fs.count < 2:                                  # the seam of a closed face
            continue
        ev = e.evaluator
        _, s0, s1 = ev.getParameterExtents()
        _, p = ev.getPointAtParameter(0.5 * (s0 + s1))
        _, n1 = fs.item(0).evaluator.getNormalAtPoint(p)
        _, n2 = fs.item(1).evaluator.getNormalAtPoint(p)
        if math.degrees(math.acos(max(-1.0, min(1.0, n1.dotProduct(n2))))) < min_angle:
            continue
        d = adsk.core.Vector3D.create(n1.x - n2.x, n1.y - n2.y, n1.z - n2.z)
        d.normalize(); d.scaleBy(0.005)
        q1 = adsk.core.Point3D.create(p.x + d.x, p.y + d.y, p.z + d.z)
        q2 = adsk.core.Point3D.create(p.x - d.x, p.y - d.y, p.z - d.z)
        if body.pointContainment(q1) == inside and body.pointContainment(q2) == inside:
            out.append(e)
    return out


# ------------------------------------------------------------------ T30 strike beam
def open_clear(file_name):
    """Open one of our TPU T1 part files and empty its timeline so a builder can rebuild it in place."""
    df = app().data.findFileById(files_named(file_name)[0])
    # always documents.open(): an instance found in app.documents can be the copy an open assembly loaded as a reference,
    # which takes edits but silently refuses to save; open() returns the real document (or the already opened one)
    doc = app().documents.open(df, True)
    doc.activate()
    des = adsk.fusion.Design.cast(doc.products.itemByProductType('DesignProductType'))
    tl = des.timeline
    if tl.count:
        tl.markerPosition = 0
        tl.deleteAllAfterMarker()
    return doc, des, des.rootComponent


def beam(b=B, save=True, name='T30 Strike beam', rebuild_from=None):
    """Four-web PLA beam spanning the deck between the side plates. End walls bear on the deck over the plates
    (z = 0); everything between them sits b['relief'] above the deck so the deck carries no bending load.
    Four bosses at the old pad-ring holes take M3 thread-forming screws from under the deck (retention only)."""
    doc, des, root = open_clear(rebuild_from) if rebuild_from else new_doc()
    z0 = Z_DECK
    r, zb, zw, zt = b['relief'], b['relief'] + b['t_bot'], b['h_top'], b['h_top'] + b['t_top']
    ye, yw = b['y_end'], b['y_wall']
    # bottom strips (tension flanges), tapered towards the walls; the underside sits b['relief'] above the deck
    # and ramps down to the deck over b['ramp'] mm at each end wall (no step notch in the tension flange)
    sk = sketch(root, z0, 'bottom strips')
    for x, tw in b['webs']:
        w0, w1 = b['strip_w'] / 2, b['strip_end_w'] / 2
        poly(sk, [(x - w1, -yw), (x + w1, -yw), (x + w0, 0.0), (x + w1, yw), (x - w1, yw), (x - w0, 0.0)])
    for s_ in (1, -1):                                    # bottom end plates tie the strip ends together along each wall
        rect(sk, b['x0'], s_ * (yw - b['end_plate']), b['x1'], s_ * yw)
    f = extrude(root, sk, zb, NEW, name='bottom strips + end plates (planform)')
    bottoms = [f.bodies.item(i) for i in range(f.bodies.count)]
    pi = root.constructionPlanes.createInput()
    pi.setByOffset(root.yZConstructionPlane, V(b['x0'] - 1.0))
    pl = root.constructionPlanes.add(pi); pl.isLightBulbOn = False
    sk = root.sketches.add(pl); sk.name = 'bottom side profile (relief + end ramps)'
    pts = [(-yw, 0.0), (-yw + b['ramp'], r), (yw - b['ramp'], r), (yw, 0.0), (yw, zb), (-yw, zb)]
    L = sk.sketchCurves.sketchLines
    sp = [sk.modelToSketchSpace(P(b['x0'] - 1.0, yy, z0 + zz)) for yy, zz in pts]
    for k in range(len(sp)):
        L.addByTwoPoints(sp[k], sp[(k + 1) % len(sp)])
    ef = root.features.extrudeFeatures
    inp = ef.createInput(sk.profiles.item(0), adsk.fusion.FeatureOperations.IntersectFeatureOperation)
    inp.setDistanceExtent(False, V(b['x1'] - b['x0'] + 2.0))
    inp.participantBodies = bottoms
    ef.add(inp).name = 'bottom relief + end ramps'
    # webs
    sk = sketch(root, z0 + zb, 'webs')
    for x, tw in b['webs']:
        rect(sk, x - tw / 2, -yw, x + tw / 2, yw)
    extrude(root, sk, zw - zb, NEW, name='webs')
    # end walls, full height from the deck (bearing over the plates)
    sk = sketch(root, z0, 'end walls')
    for s in (1, -1):
        rect(sk, b['x0'], s * yw, b['x1'], s * ye)
    extrude(root, sk, zw, NEW, name='end walls')
    # top flange: plate over the pedestal zone + strips over the webs to the walls
    sk = sketch(root, z0 + zw, 'top flange')
    rect(sk, b['x0'], -b['flange_y'], b['x1'], b['flange_y'])
    for x, tw in b['webs'] if b['flange_y'] < ye - 1e-6 else ():
        for s in (1, -1):
            rect(sk, x - b['strip_w'] / 2, s * b['flange_y'], x + b['strip_w'] / 2, s * ye)
    extrude(root, sk, b['t_top'], NEW, name='top flange')
    # 45-degree gussets under the flange beyond the outer webs (6 mm overhang): printable upright without support,
    # and they carry the pedestal rim / edge into the outer webs
    if b.get('gussets'):
        (wa, ta), (wb, tb) = b['webs'][0], b['webs'][-1]
        pl = None
        for off in (-yw, yw):                             # the XZ plane normal may point either way: want the plane at y = -yw
            pi = root.constructionPlanes.createInput()
            pi.setByOffset(root.xZConstructionPlane, V(off))
            pl = root.constructionPlanes.add(pi)
            if abs(pl.geometry.origin.y / MM + yw) < 1e-3:
                break
            pl.deleteMe()
        pl.isLightBulbOn = False
        sk = root.sketches.add(pl); sk.name = 'flange edge gussets'
        L = sk.sketchCurves.sketchLines
        for xe, xf in ((b['x0'], wa - ta / 2), (b['x1'], wb + tb / 2)):
            d = abs(xf - xe)
            tri = [(xe, zw), (xf, zw), (xf, zw - d)]
            sp = [sk.modelToSketchSpace(P(x_, -yw, z0 + z_)) for x_, z_ in tri]
            for k in range(3):
                L.addByTwoPoints(sp[k], sp[(k + 1) % 3])
        ef = root.features.extrudeFeatures
        coll = adsk.core.ObjectCollection.create()
        for i in range(sk.profiles.count):
            coll.add(sk.profiles.item(i))
        inp = ef.createInput(coll, NEW)
        inp.setDistanceExtent(False, V(2 * yw))
        f = ef.add(inp)
        if abs(f.bodies.item(0).boundingBox.maxPoint.y / MM - yw) > 0.01:
            f.deleteMe(); inp = ef.createInput(coll, NEW); inp.setDistanceExtent(False, V(-2 * yw)); f = ef.add(inp)
        f.name = 'flange edge gussets 45 deg'
    # screw bosses
    sk = sketch(root, z0, 'bosses')
    for x, y in b['bosses']:
        circle(sk, x, y, b['boss_d'])
    extrude(root, sk, zt, NEW, name='screw bosses')
    # pedestal locating rim
    sk = sketch(root, z0 + zt, 'pedestal rim')
    circle(sk, C[0], C[1], 2 * b['rim_r'][0]); circle(sk, C[0], C[1], 2 * b['rim_r'][1])
    ring = [p for p in sk.profiles if p.profileLoops.count == 2]
    f_rim = extrude(root, sk, b['rim_h'], NEW, name='pedestal rim', profiles=ring)
    if b.get('rim_lead'):                                 # lead-in chamfer on the rim's inner top edge (pushing the TPU in)
        rb = f_rim.bodies.item(0)
        es = adsk.core.ObjectCollection.create()
        for e in rb.edges:
            g = e.geometry
            if isinstance(g, adsk.core.Circle3D) and abs(g.center.z / MM - (z0 + zt + b['rim_h'])) < 1e-3 and abs(g.radius / MM - b['rim_r'][0]) < 1e-3:
                es.add(e)
        ci = root.features.chamferFeatures.createInput2()
        ci.chamferEdgeSets.addEqualDistanceChamferEdgeSet(es, V(b['rim_lead']), True)
        root.features.chamferFeatures.add(ci).name = 'rim lead-in C%g' % b['rim_lead']
    body = join_all(root, 'one beam')
    body.name = 'Strike beam'
    edges = adsk.core.ObjectCollection.create()
    for e in body.edges:
        g = e.geometry
        if not isinstance(g, adsk.core.Line3D):
            continue
        a, c2 = e.startVertex.geometry, e.endVertex.geometry
        if abs(a.x - c2.x) > 1e-6 or abs(a.z - c2.z) > 1e-6 or abs(a.y - c2.y) < 1.0:
            continue
        xx, zz = a.x / MM, a.z / MM - z0
        if any(abs(xx - (wx + sg * tw / 2)) < 1e-3 for wx, tw in b['webs'] for sg in (1, -1)) and (abs(zz - zb) < 1e-3 or abs(zz - zw) < 1e-3):
            edges.add(e)
    notes = []
    def try_fillet(coll, rad, label):
        if not coll.count:
            notes.append('%s: no edges' % label); return
        fi = root.features.filletFeatures.createInput()
        fi.addConstantRadiusEdgeSet(coll, V(rad), True)
        try:
            root.features.filletFeatures.add(fi).name = '%s R%g' % (label, rad)
            notes.append('%s: R%g on %d edges' % (label, rad, coll.count))
        except RuntimeError as ex:
            notes.append('%s failed: %s' % (label, str(ex)[:80]))
    if b.get('strip_corner'):                             # plan-view corners where the bottom strips run into the end plates (tension flange)
        cc = adsk.core.ObjectCollection.create()
        for e in body.edges:
            g = e.geometry
            if isinstance(g, adsk.core.Line3D):
                a, c2 = e.startVertex.geometry, e.endVertex.geometry
                if abs(a.x - c2.x) < 1e-6 and abs(a.y - c2.y) < 1e-6 and abs(abs(a.y / MM) - (yw - b['end_plate'])) < 1e-3 and \
                   min(a.z, c2.z) / MM - z0 > r - 1e-3 and max(a.z, c2.z) / MM - z0 < zb + 1e-3:
                    cc.add(e)
        try_fillet(cc, b['strip_corner'], 'strip-to-end-plate')
        body = root.bRepBodies.item(0)
        edges = adsk.core.ObjectCollection.create()       # re-collect after the fillet
        for e in body.edges:
            g = e.geometry
            if not isinstance(g, adsk.core.Line3D):
                continue
            a, c2 = e.startVertex.geometry, e.endVertex.geometry
            if abs(a.x - c2.x) > 1e-6 or abs(a.z - c2.z) > 1e-6 or abs(a.y - c2.y) < 1.0:
                continue
            xx, zz = a.x / MM, a.z / MM - z0
            if any(abs(xx - (wx + sg * tw / 2)) < 1e-3 for wx, tw in b['webs'] for sg in (1, -1)) and (abs(zz - zb) < 1e-3 or abs(zz - zw) < 1e-3):
                edges.add(e)
    try_fillet(edges, b['fillet'], 'web junctions')
    body = root.bRepBodies.item(0)
    wall = adsk.core.ObjectCollection.create()           # bottom plate / strip tops meeting the end-wall inner faces
    for e in body.edges:
        g = e.geometry
        if isinstance(g, adsk.core.Line3D):
            a, c2 = e.startVertex.geometry, e.endVertex.geometry
            if abs(a.y - c2.y) < 1e-6 and abs(a.z - c2.z) < 1e-6 and abs(abs(a.y / MM) - yw) < 1e-3 and abs(a.z / MM - z0 - zb) < 1e-3 and abs(a.x - c2.x) > 0.1:
                wall.add(e)
    try_fillet(wall, 2.0, 'bottom-to-wall')
    body = root.bRepBodies.item(0)
    bos = adsk.core.ObjectCollection.create()             # boss / flange-underside circles
    for e in body.edges:
        g = e.geometry
        if isinstance(g, (adsk.core.Circle3D, adsk.core.Arc3D)) and abs(g.center.z / MM - z0 - zw) < 1e-3 and abs(g.radius / MM - b['boss_d'] / 2) < 1e-3:
            bos.add(e)
    try_fillet(bos, b.get('boss_fillet', 1.5), 'boss-to-flange')
    if b.get('boss_roots'):                               # boss into the bottom strips (top and relieved underside) and into the webs
        rt, rb_, rw = b['boss_roots']
        rb = b['boss_d'] / 2
        for zz, rad, lab in ((zb, rt, 'boss-to-strip top'), (r, rb_, 'boss-to-strip underside')):
            body = root.bRepBodies.item(0)
            cc = adsk.core.ObjectCollection.create()
            for e in body.edges:
                g = e.geometry
                if isinstance(g, (adsk.core.Circle3D, adsk.core.Arc3D)) and abs(g.center.z / MM - z0 - zz) < 1e-3 and abs(g.radius / MM - rb) < 1e-3:
                    cc.add(e)
            try_fillet(cc, rad, lab)
        body = root.bRepBodies.item(0)
        cc = adsk.core.ObjectCollection.create()
        faces_x = [wx + sg * tw / 2 for wx, tw in b['webs'] for sg in (1, -1)]
        for e in body.edges:
            g = e.geometry
            if isinstance(g, adsk.core.Line3D):
                a, c2 = e.startVertex.geometry, e.endVertex.geometry
                if abs(a.x - c2.x) < 1e-6 and abs(a.y - c2.y) < 1e-6 and any(abs(a.x / MM - f) < 1e-3 for f in faces_x) and \
                   any(abs((a.x / MM - bx)**2 + (a.y / MM - by)**2 - rb**2) < 1e-2 for bx, by in b['bosses']):
                    cc.add(e)
        try_fillet(cc, rw, 'boss-to-web')
        body = root.bRepBodies.item(0)
    fillet_note = '; '.join(notes)
    # payload tie lugs: tabs flush with the flange top, sticking 7 mm out over the side-plate tops, each with a slot for
    # a 4.8 mm releasable cable tie; outside the cap (r 40) and 15 mm below its top, so a falling weight cannot reach them
    if b.get('lugs_x'):
        L_ = b['lug']
        sk = sketch(root, z0 + zt - L_['t'], 'tie lugs')
        for x in b['lugs_x']:
            for s_ in (1, -1):
                rect(sk, x - L_['w'] / 2, s_ * ye, x + L_['w'] / 2, s_ * (ye + L_['out']))
        f = extrude(root, sk, L_['t'], JOIN, body, 'payload tie lugs')
        sk = sketch(root, z0 + zt - L_['t'], 'tie slots')
        sw, sh = L_['slot']
        for x in b['lugs_x']:
            for s_ in (1, -1):
                yc = s_ * (ye + L_['out'] - 1.5 - sh / 2)
                rect(sk, x - sw / 2, yc - sh / 2, x + sw / 2, yc + sh / 2)
        extrude(root, sk, L_['t'], CUT, body, 'tie slots')
    if b.get('detail_fillets', True):
        body = root.bRepBodies.item(0)
        def lines(pred):
            c = adsk.core.ObjectCollection.create()
            for e in body.edges:
                g = e.geometry
                if isinstance(g, adsk.core.Line3D):
                    a, c2 = e.startVertex.geometry, e.endVertex.geometry
                    if pred(a.x / MM, a.y / MM, a.z / MM - z0, c2.x / MM, c2.y / MM, c2.z / MM - z0):
                        c.add(e)
            return c
        web_faces = [wx + sg * tw / 2 for wx, tw in b['webs'] for sg in (1, -1)]
        # vertical re-entrant corners where the webs run into the end walls (shear transfer into the supports)
        try_fillet(lines(lambda x0, y0, z0_, x1, y1, z1: abs(x0 - x1) < 1e-4 and abs(y0 - y1) < 1e-4 and abs(abs(y0) - yw) < 1e-3
                         and any(abs(x0 - f) < 1e-3 for f in web_faces) and min(z0_, z1) > zb - 1e-3), 1.5, 'web-to-end-wall')
        body = root.bRepBodies.item(0)
        # flange underside meeting the end-wall inner faces, between the webs
        try_fillet(lines(lambda x0, y0, z0_, x1, y1, z1: abs(y0 - y1) < 1e-4 and abs(z0_ - z1) < 1e-4 and abs(abs(y0) - yw) < 1e-3
                         and abs(z0_ - zw) < 1e-3 and abs(x0 - x1) > 0.5), 1.5, 'flange-to-end-wall')
        body = root.bRepBodies.item(0)
        # tie-lug roots on the end-wall outer faces
        if b.get('lugs_x'):
            try_fillet(lines(lambda x0, y0, z0_, x1, y1, z1: abs(y0 - y1) < 1e-4 and abs(z0_ - z1) < 1e-4 and abs(abs(y0) - ye) < 1e-3
                             and abs(z0_ - (zt - b['lug']['t'])) < 1e-3 and abs(x0 - x1) > 0.5), 1.0, 'lug roots')
            body = root.bRepBodies.item(0)
        fillet_note = '; '.join(notes)
    oe = b.get('outer_edges')
    if b.get('bed_chamfer'):                              # elephant-foot chamfer on the outer bed-side edges (walls, bosses)
        body = root.bRepBodies.item(0)
        es = adsk.core.ObjectCollection.create()
        for e in body.edges:
            g = e.geometry
            a, c2 = e.startVertex.geometry if e.startVertex else None, e.endVertex.geometry if e.endVertex else None
            if isinstance(g, adsk.core.Line3D):
                if abs(a.z / MM - z0) > 1e-3 or abs(c2.z / MM - z0) > 1e-3:
                    continue
                ya, yb, xa, xb = a.y / MM, c2.y / MM, a.x / MM, c2.x / MM
                wall_out = abs(abs(ya) - ye) < 1e-3 and abs(abs(yb) - ye) < 1e-3
                wall_end = abs(xa - xb) < 1e-4 and (abs(xa - b['x0']) < 1e-3 or abs(xa - b['x1']) < 1e-3) and min(abs(ya), abs(yb)) > yw - 1e-3
                if wall_out or wall_end:
                    es.add(e)
            elif isinstance(g, (adsk.core.Circle3D, adsk.core.Arc3D)) and abs(g.center.z / MM - z0) < 1e-3 and abs(g.radius / MM - b['boss_d'] / 2) < 1e-3:
                es.add(e)
        if es.count:
            ci = root.features.chamferFeatures.createInput2()
            ci.chamferEdgeSets.addEqualDistanceChamferEdgeSet(es, V(b['bed_chamfer']), True)
            try:
                root.features.chamferFeatures.add(ci).name = 'bed-side chamfer C%g (%d edges)' % (b['bed_chamfer'], es.count)
                notes.append('bed chamfer: C%g on %d edges' % (b['bed_chamfer'], es.count))
            except RuntimeError as ex:
                notes.append('bed chamfer failed: %s' % str(ex)[:80])
            fillet_note = '; '.join(notes)
        body = root.bRepBodies.item(0)
    # pilot holes for M3 thread-forming screws from below (12 deep)
    sk = sketch(root, z0, 'pilot holes')
    for x, y in b['bosses']:
        circle(sk, x, y, b['pilot_d'])
    extrude(root, sk, 12.0, CUT, body, 'M3 pilot holes')
    if b.get('sharp_roots'):                              # the re-entrant edges left over: gusset roots, rim roots, pilot hole bottoms
        sr = b['sharp_roots']
        z_pilot, z_rim, r_o, r_i = z0 + 12.0, z0 + zt, b['rim_r'][1], b['rim_r'][0]
        def at_z(e, z):
            q = e.boundingBox
            return abs(q.minPoint.z / MM - z) < 1e-3 and abs(q.maxPoint.z / MM - z) < 1e-3
        def is_circle(e, rad):
            return isinstance(e.geometry, adsk.core.Circle3D) and abs(e.geometry.radius / MM - rad) < 1e-3
        for label, rad, pick in (('gusset roots', sr['gusset'], lambda e: e.boundingBox.minPoint.z / MM > z0 + 8.0 and e.boundingBox.maxPoint.z / MM < z0 + zw + 0.2 and not at_z(e, z_pilot)),
                                 ('rim outer root', sr['rim_outer'], lambda e: at_z(e, z_rim) and is_circle(e, r_o)),
                                 ('rim inner root', sr['rim_inner'], lambda e: at_z(e, z_rim) and is_circle(e, r_i)),
                                 ('pilot hole bottoms', sr['pilot'], lambda e: at_z(e, z_pilot)),
                                 ('relief ramp kink', sr['ramp_kink'], lambda e: at_z(e, z0 + r))):
            body = root.bRepBodies.item(0)
            es = adsk.core.ObjectCollection.create()
            for e in concave_edges(body, 1.0):
                if pick(e):
                    es.add(e)
            if not es.count:
                raise RuntimeError('no edges selected for ' + label)
            fi = root.features.filletFeatures.createInput()
            fi.addConstantRadiusEdgeSet(es, V(rad), True)
            root.features.filletFeatures.add(fi).name = '%s R%g' % (label, rad)
            notes.append('%s: R%g on %d edges' % (label, rad, es.count))
        body = root.bRepBodies.item(0)
        if oe:                                            # sharp outside edges; only the bed chamfers and the rim's lead-in chamfer stay
            z_t, z_w, z_st, z_un = z0 + zt, z0 + zw, z0 + zb, z0 + r
            def in_z(e, lo, hi):
                q_ = e.boundingBox
                return q_.minPoint.z / MM > lo - 1e-3 and q_.maxPoint.z / MM < hi + 1e-3
            def on_x_side(e):
                q_ = e.boundingBox
                return min(abs(q_.minPoint.x / MM - b['x0']), abs(q_.maxPoint.x / MM - b['x1'])) < 3.5
            for label, radii, pick in (('outer corners', (oe['corner'], 2.0, 1.5), lambda e: isinstance(e.geometry, adsk.core.Line3D) and (e.boundingBox.maxPoint.z - e.boundingBox.minPoint.z) / MM > 10.0
                                        and abs(abs(e.boundingBox.minPoint.y / MM) - ye) < 1e-3),
                                       ('rim top', (oe['rim_top'],), lambda e: at_z(e, z_rim + b['rim_h']) and is_circle(e, r_o)),
                                       ('top edge, long sides', oe['top_y'], lambda e: at_z(e, z_t) and abs(abs(e.boundingBox.minPoint.y / MM) - ye) < 3.5 and abs(e.boundingBox.minPoint.y - e.boundingBox.maxPoint.y) / MM < 3.5),
                                       ('top edge, ends', oe['top_x'], lambda e: in_z(e, z_t - 0.2, z_t + 0.3) and on_x_side(e)),
                                       ('gusset outer edges', oe['gusset'], lambda e: in_z(e, z_w - 3.0, z_w + 0.1) and on_x_side(e)),
                                       ('strip top edges', oe['strip_top'], lambda e: in_z(e, z_st - 0.1, z_w - 2.0)),
                                       ('strip underside edges', oe['strip_under'], lambda e: in_z(e, z_un - 0.1, z_un + 0.3))):
                body = root.bRepBodies.item(0)
                sel = [e for e in convex_edges(body) if pick(e)]
                if not sel:
                    notes.append('%s: no edges' % label); continue
                done = False
                for rad in radii:
                    es = adsk.core.ObjectCollection.create()
                    for e in sel:
                        es.add(e)
                    fi = root.features.filletFeatures.createInput()
                    fi.addConstantRadiusEdgeSet(es, V(rad), True)
                    try:
                        root.features.filletFeatures.add(fi).name = '%s R%g' % (label, rad)
                        notes.append('%s: R%g on %d edges' % (label, rad, len(sel)))
                        done = True
                        break
                    except RuntimeError as ex:
                        notes.append('%s R%g failed: %s' % (label, rad, str(ex)[28:62]))
                if not done:
                    notes.append('%s: NOT DONE' % label)
            body = root.bRepBodies.item(0)
        fillet_note = '; '.join(notes)
    body.material = material(des, 'PLA')
    hide_sketches(root)
    rep = report(body)
    rep['fillets'] = fillet_note
    rep['sharp_outside'] = [(round(e.length / MM, 1), [round(v / MM, 1) for v in (e.boundingBox.minPoint.x, e.boundingBox.minPoint.y, e.boundingBox.minPoint.z, e.boundingBox.maxPoint.x, e.boundingBox.maxPoint.y, e.boundingBox.maxPoint.z)]) for e in convex_edges(body)]
    rep['sharp_left'] = [round(e.length / MM, 1) for e in concave_edges(body, 1.0)]
    if save:
        save_new(doc, name, 'T1 TPU roof: four-web strike beam, end walls on the deck over the side plates')
    return rep


# ------------------------------------------------------------------ T31 TPU pedestal
def pedestal(p=PED, save=True, name='T31 TPU pedestal D70', rebuild_from=None):
    """TPU cushion, 9.5 mm tall (rule: cushion <= 10 mm). Three Ø5.0 x 2.5 blind holes in the top grip the PLA dowels
    of the cap, so the TPU part itself has no protrusions."""
    doc, des, root = open_clear(rebuild_from) if rebuild_from else new_doc()
    z0 = Z_DECK + B['h_top'] + B['t_top']
    sk = sketch(root, z0, 'pedestal')
    circle(sk, C[0], C[1], p['d'])
    extrude(root, sk, p['h'], NEW, name='pedestal D%g x %g' % (p['d'], p['h']))
    body = root.bRepBodies.item(0)
    body.name = 'TPU pedestal'
    if p.get('bed_chamfer'):
        es = adsk.core.ObjectCollection.create()
        for e in body.edges:
            if isinstance(e.geometry, adsk.core.Circle3D) and abs(e.geometry.center.z / MM - z0) < 1e-3:
                es.add(e)
        ci = root.features.chamferFeatures.createInput2()
        ci.chamferEdgeSets.addEqualDistanceChamferEdgeSet(es, V(p['bed_chamfer']), True)
        root.features.chamferFeatures.add(ci).name = 'bed edge C%g' % p['bed_chamfer']
        body = root.bRepBodies.item(0)
    sk = sketch(root, z0 + p['h'], 'pin holes')
    for a_ in (90.0, 210.0, 330.0):
        circle(sk, C[0] + p['peg_r'] * math.cos(math.radians(a_)), C[1] + p['peg_r'] * math.sin(math.radians(a_)), CAP['hole_d'])
    holes = [pr for pr in sk.profiles if pr.profileLoops.count == 1 and pr.areaProperties().area < 1.0]
    extrude(root, sk, -CAP['hole_depth'], CUT, body, 'pin holes', profiles=holes)
    body.material = material(des, 'TPU')
    hide_sketches(root)
    rep = report(body)
    if save:
        save_new(doc, name, 'T1 TPU roof: TPU 95A gyroid pedestal D78 x 9.5 (density set in the slicer); 3 holes grip the cap dowels')
    return rep


# ------------------------------------------------------------------ T32 cap
def cap(c=CAP, p=PED, save=True, name='T32 Strike cap D80', rebuild_from=None):
    doc, des, root = open_clear(rebuild_from) if rebuild_from else new_doc()
    z0 = Z_DECK + B['h_top'] + B['t_top'] + p['h']
    sk = sketch(root, z0, 'cap')
    circle(sk, C[0], C[1], c['d'])
    extrude(root, sk, c['t'], NEW, name='cap D%g x %g' % (c['d'], c['t']))
    if not c.get('dowel'):
        sk = sketch(root, z0, 'locating pins')
        for a_ in (90.0, 210.0, 330.0):
            circle(sk, C[0] + p['peg_r'] * math.cos(math.radians(a_)), C[1] + p['peg_r'] * math.sin(math.radians(a_)), p['peg_d'])
        pins = [pr for pr in sk.profiles if pr.profileLoops.count == 1 and pr.areaProperties().area < 1.0]
        extrude(root, sk, -p['peg_h'], NEW, name='locating pins D%g x %g' % (p['peg_d'], p['peg_h']), profiles=pins)
    body = join_all(root, 'cap + pins')
    body.name = 'Strike cap'
    if c.get('cup'):                                      # payload cup rim for the strength event (T32 v2)
        rid, rod, rh = c['cup']
        z_top = z0 + c['t']
        sk = sketch(root, z_top, 'payload cup rim')
        if c.get('cup_notch'):                            # C-shaped rim with round ends, open towards +X
            rm, re_ = (rid + rod) / 4, (rod - rid) / 4    # mid radius, end radius
            ph = math.asin((c['cup_notch'] + re_) / rm)   # angle of the end centres
            def pc(r_, a_):
                return P(C[0] + r_ * math.cos(a_), C[1] + r_ * math.sin(a_))
            A = sk.sketchCurves.sketchArcs
            A.addByThreePoints(pc(rod / 2, ph), pc(rod / 2, math.pi), pc(rod / 2, -ph))
            A.addByThreePoints(pc(rid / 2, ph), pc(rid / 2, math.pi), pc(rid / 2, -ph))
            for sg in (1, -1):
                ex, ey = C[0] + rm * math.cos(ph), C[1] + sg * rm * math.sin(ph)
                A.addByThreePoints(pc(rod / 2, sg * ph), P(ex + re_ * math.sin(ph), ey - sg * re_ * math.cos(ph)), pc(rid / 2, sg * ph))
            extrude(root, sk, rh, JOIN, body, 'payload cup rim ID%g OD%g x %g, %g mm gap' % (rid, rod, rh, 2 * c['cup_notch']))
            body = root.bRepBodies.item(0)
            for (z, rad, nm) in ((z_top, 1.5, 'root R1.5'), (z_top + rh, 1.5, 'top R1.5')):
                es = adsk.core.ObjectCollection.create()
                for e in body.edges:
                    g = e.geometry
                    if isinstance(g, adsk.core.Arc3D) and abs(g.center.z / MM - z) < 1e-3 and min(abs(g.radius / MM - q) for q in (rid / 2, rod / 2, re_)) < 1e-3:
                        es.add(e)
                fi = root.features.filletFeatures.createInput(); fi.addConstantRadiusEdgeSet(es, V(rad), True)
                root.features.filletFeatures.add(fi).name = 'cup rim ' + nm
            body = root.bRepBodies.item(0)
        else:
            circle(sk, C[0], C[1], rid); circle(sk, C[0], C[1], rod)
            ring_ = [q for q in sk.profiles if q.profileLoops.count == 2]
            extrude(root, sk, rh, JOIN, body, 'payload cup rim ID%g OD%g x %g' % (rid, rod, rh), profiles=ring_)
            fo, fi_, to, ti = c.get('cup_fillets', (2.0, 1.0, 1.5, 1.5))
            for (z, rr, rad, nm) in ((z_top, rod / 2, fo, 'outer root R%g' % fo), (z_top, rid / 2, fi_, 'inner root R%g' % fi_),
                                     (z_top + rh, rod / 2, to, 'outer top R%g' % to), (z_top + rh, rid / 2, ti, 'inner top R%g' % ti)):
                es = adsk.core.ObjectCollection.create()
                for e in body.edges:
                    g = e.geometry
                    if isinstance(g, adsk.core.Circle3D) and abs(g.center.z / MM - z) < 1e-3 and abs(g.radius / MM - rr) < 1e-3:
                        es.add(e)
                fi = root.features.filletFeatures.createInput(); fi.addConstantRadiusEdgeSet(es, V(rad), True)
                root.features.filletFeatures.add(fi).name = 'cup rim ' + nm
    if c.get('cup') and c.get('cup_saddle'):              # the 1 kg lies along the car, hook forward: rear rim stops it, this saddle cradles it
        Rs, lift = c['cup_saddle']
        z_ax = z0 + c['t'] + lift + Rs
        pi = root.constructionPlanes.createInput()
        pi.setByOffset(root.yZConstructionPlane, V(C[0] + 20.0))
        pl = root.constructionPlanes.add(pi); pl.isLightBulbOn = False
        sk = root.sketches.add(pl); sk.name = 'payload saddle'
        sk.sketchCurves.sketchCircles.addByCenterRadius(sk.modelToSketchSpace(P(C[0] + 20.0, C[1], z_ax)), Rs * MM)
        extrude(root, sk, 22.0, CUT, body, 'payload saddle R%g across the front rim' % Rs)
        body = root.bRepBodies.item(0)
        if c.get('saddle_fillet'):
            es = adsk.core.ObjectCollection.create()
            for f in body.faces:
                if isinstance(f.geometry, adsk.core.Cylinder) and abs(f.geometry.radius / MM - Rs) < 1e-3:
                    for e in f.edges:
                        es.add(e)
            fi = root.features.filletFeatures.createInput(); fi.addConstantRadiusEdgeSet(es, V(c['saddle_fillet']), True)
            root.features.filletFeatures.add(fi).name = 'saddle exit R%g' % c['saddle_fillet']
            body = root.bRepBodies.item(0)
    if c.get('stop'):                                     # flat top, nothing inside the landing zone: only this short arc stands above it
        st = c['stop']
        z_top = z0 + c['t']
        r1, r2 = st['r']
        xf, w_ = C[0] - r1, st['half_w']                  # flat front face (the weight's base bears on it), blunt ends at +-half_w
        xw = C[0] - math.sqrt(r2 ** 2 - w_ ** 2)
        sk = sketch(root, z_top, 'rear stop')
        sk.sketchCurves.sketchArcs.addByThreePoints(P(xw, w_), P(C[0] - r2, C[1]), P(xw, -w_))
        poly(sk, ((xw, -w_), (xf, -w_), (xf, w_), (xw, w_)))
        sk.sketchCurves.sketchLines.item(sk.sketchCurves.sketchLines.count - 1).deleteMe()   # the closing line of poly() would cut across the crescent
        extrude(root, sk, st['h'], JOIN, body, 'rear stop')
        body = root.bRepBodies.item(0)
        def z_edges(z, skip_outer=False):
            es_ = adsk.core.ObjectCollection.create()
            for e in body.edges:
                q = e.boundingBox
                if abs(q.minPoint.z / MM - z) < 1e-3 and abs(q.maxPoint.z / MM - z) < 1e-3:
                    if not (skip_outer and isinstance(e.geometry, adsk.core.Circle3D)):
                        es_.add(e)
            return es_
        ends = adsk.core.ObjectCollection.create()
        for e in body.edges:
            q = e.boundingBox
            if isinstance(e.geometry, adsk.core.Line3D) and abs(q.maxPoint.z - q.minPoint.z) / MM > st['h'] - 1e-3 and abs(q.minPoint.z / MM - z_top) < 1e-3:
                ends.add(e)
        fi = root.features.filletFeatures.createInput(); fi.addConstantRadiusEdgeSet(ends, V(st['end_fillet']), False)
        root.features.filletFeatures.add(fi).name = 'stop ends R%g' % st['end_fillet']
        body = root.bRepBodies.item(0)
        fi = root.features.filletFeatures.createInput(); fi.addConstantRadiusEdgeSet(z_edges(z_top + st['h']), V(st['top_fillet']), True)
        root.features.filletFeatures.add(fi).name = 'stop top R%g' % st['top_fillet']
        body = root.bRepBodies.item(0)
        fi = root.features.filletFeatures.createInput(); fi.addConstantRadiusEdgeSet(z_edges(z_top, True), V(st['root_fillet']), True)
        root.features.filletFeatures.add(fi).name = 'stop root R%g' % st['root_fillet']
        body = root.bRepBodies.item(0)
    if c.get('edges'):                                  # C0.4 on the bed-side outer edge (elephant foot), R1 on the top outer edge
        cb, rt = c['edges']
        for z, kind, d in ((z0, 'C', cb), (z0 + c['t'], 'R', rt)):
            es = adsk.core.ObjectCollection.create()
            for e in body.edges:
                g = e.geometry
                if isinstance(g, adsk.core.Circle3D) and abs(g.center.z / MM - z) < 1e-3 and abs(g.radius / MM - c['d'] / 2) < 1e-3:
                    es.add(e)
            if kind == 'C':
                ci = root.features.chamferFeatures.createInput2()
                ci.chamferEdgeSets.addEqualDistanceChamferEdgeSet(es, V(d), True)
                root.features.chamferFeatures.add(ci).name = 'cap bed edge C%g' % d
            else:
                fi = root.features.filletFeatures.createInput(); fi.addConstantRadiusEdgeSet(es, V(d), True)
                root.features.filletFeatures.add(fi).name = 'cap top edge R%g' % d
    if c.get('groove'):
        gr = c['groove']
        x_end = gr['x_end']
        z_top = z0 + c['t']
        R_, d_, rb = gr['R'], gr['d'], gr['fillet']       # the blends are in the cut profile: a fillet on these edges fails at the stop and the cap edge
        zc = z_top - d_ + R_
        yb = math.sqrt((R_ + rb) ** 2 - (R_ - d_ + rb) ** 2)                  # blend centre (yb, z_top - rb), tangent to the top plane and the groove
        ux, uz = -yb / (R_ + rb), (R_ - d_ + rb) / (R_ + rb)                  # from the blend centre towards the groove axis
        yt, zt = yb + ux * rb, z_top - rb + uz * rb                           # tangent point on the groove
        am = (math.atan2(uz, ux) + math.pi / 2) / 2
        ym, zm = yb + rb * math.cos(am), z_top - rb + rb * math.sin(am)       # mid point of the blend arc
        pi = root.constructionPlanes.createInput()
        pi.setByOffset(root.yZConstructionPlane, V(x_end - 2.0))
        pl = root.constructionPlanes.add(pi); pl.isLightBulbOn = False
        sk = root.sketches.add(pl); sk.name = 'payload groove'
        q = lambda y, z: sk.modelToSketchSpace(P(x_end - 2.0, y, z))
        A, L_ = sk.sketchCurves.sketchArcs, sk.sketchCurves.sketchLines
        A.addByThreePoints(q(-yt, zt), q(0.0, z_top - d_), q(yt, zt))
        A.addByThreePoints(q(yt, zt), q(ym, zm), q(yb, z_top))
        A.addByThreePoints(q(-yb, z_top), q(-ym, zm), q(-yt, zt))
        for (a0, b0), (a1, b1) in (((yb, z_top), (yb, z_top + 1.0)), ((yb, z_top + 1.0), (-yb, z_top + 1.0)), ((-yb, z_top + 1.0), (-yb, z_top))):
            L_.addByTwoPoints(q(a0, b0), q(a1, b1))
        extrude(root, sk, 90.0, CUT, body, 'payload groove R%g x %g deep, R%g edges' % (R_, d_, rb))
        body = root.bRepBodies.item(0)
        # add the end wall back with round corners in plan, which a cut straight to a plane cannot give
        rc = gr['corner']
        k_ = rc * math.sqrt(0.5)
        sk = sketch(root, z_top, 'groove end wall')
        for sg in (1, -1):
            sk.sketchCurves.sketchArcs.addByThreePoints(P(x_end, sg * (yb - rc)), P(x_end + rc - k_, sg * (yb - rc + k_)), P(x_end + rc, sg * yb))
        L_ = sk.sketchCurves.sketchLines
        for (x0_, y0_), (x1_, y1_) in (((x_end, yb - rc), (x_end, -(yb - rc))), ((x_end + rc, yb), (x_end + rc, yb + 2.0)), ((x_end + rc, yb + 2.0), (x_end - 4.0, yb + 2.0)),
                                       ((x_end - 4.0, yb + 2.0), (x_end - 4.0, -(yb + 2.0))), ((x_end - 4.0, -(yb + 2.0)), (x_end + rc, -(yb + 2.0))), ((x_end + rc, -(yb + 2.0)), (x_end + rc, -yb))):
            L_.addByTwoPoints(P(x0_, y0_), P(x1_, y1_))
        extrude(root, sk, -(d_ + 0.5), JOIN, body, 'groove end wall with R%g plan corners' % rc)
        body = root.bRepBodies.item(0)
        def wall_edges(top):
            out, seen = adsk.core.ObjectCollection.create(), set()
            for f in body.faces:
                g = f.geometry
                q_ = f.boundingBox
                is_wall = (isinstance(g, adsk.core.Plane) and abs(q_.minPoint.x / MM - x_end) < 1e-3 and abs(q_.maxPoint.x / MM - x_end) < 1e-3) or \
                          (isinstance(g, adsk.core.Cylinder) and abs(g.radius / MM - rc) < 1e-3 and q_.maxPoint.x / MM < x_end + rc + 1e-3 and q_.minPoint.z / MM > z_top - d_ - 0.5)
                if is_wall:
                    for e in f.edges:
                        qe = e.boundingBox
                        if e.tempId in seen:
                            continue
                        seen.add(e.tempId)
                        if top and abs(qe.minPoint.z / MM - z_top) < 1e-3 and abs(qe.maxPoint.z / MM - z_top) < 1e-3:
                            out.add(e)
                        elif not top and isinstance(e.geometry, adsk.core.Arc3D) and qe.minPoint.z / MM < z_top - d_ + 0.5:   # the rest of the chain follows by tangency
                            out.add(e)
            return out
        if gr.get('wall_top'):                            # top first: the root fillet will not start at the zero-height ends otherwise
            fi = root.features.filletFeatures.createInput(); fi.addConstantRadiusEdgeSet(wall_edges(True), V(gr['wall_top']), True)
            root.features.filletFeatures.add(fi).name = 'groove end wall top R%g' % gr['wall_top']
            body = root.bRepBodies.item(0)
        if gr.get('wall_root'):
            fi = root.features.filletFeatures.createInput(); fi.addConstantRadiusEdgeSet(wall_edges(False), V(gr['wall_root']), True)
            root.features.filletFeatures.add(fi).name = 'groove end wall root R%g' % gr['wall_root']
            body = root.bRepBodies.item(0)
        # round where the groove leaves through the cap's front edge
        ex = adsk.core.ObjectCollection.create()
        for f in body.faces:
            g = f.geometry
            if isinstance(g, adsk.core.Cylinder) and (abs(g.radius / MM - R_) < 1e-3 or abs(g.radius / MM - rb) < 1e-3):
                for e in f.edges:
                    if e.boundingBox.minPoint.x / MM > C[0] + 25.0 and not isinstance(e.geometry, adsk.core.Line3D):
                        ex.add(e)
        if gr.get('exit'):
            fi = root.features.filletFeatures.createInput(); fi.addConstantRadiusEdgeSet(ex, V(gr['exit']), True)
            root.features.filletFeatures.add(fi).name = 'groove front exit R%g' % gr['exit']
            body = root.bRepBodies.item(0)
    if c.get('dowel'):                                    # three blind dowel holes in the underside
        dw = c['dowel']
        sk = sketch(root, z0, 'dowel holes')
        for a_ in dw.get('angles', (90.0, 210.0, 330.0)):   # all three under the remaining rim
            circle(sk, C[0] + p['peg_r'] * math.cos(math.radians(a_)), C[1] + p['peg_r'] * math.sin(math.radians(a_)), dw['hole_d'])
        holes = [pr for pr in sk.profiles if pr.profileLoops.count == 1 and pr.areaProperties().area < 1.0]
        extrude(root, sk, dw['hole_depth'], CUT, body, 'dowel holes D%g x %g' % (dw['hole_d'], dw['hole_depth']), profiles=holes)
        es = adsk.core.ObjectCollection.create()        # 0.4 mm lead-in chamfer at the hole mouths
        for e in body.edges:
            g = e.geometry
            if isinstance(g, adsk.core.Circle3D) and abs(g.center.z / MM - z0) < 1e-3 and abs(g.radius / MM - dw['hole_d'] / 2) < 1e-3:
                es.add(e)
        if es.count:
            ci = root.features.chamferFeatures.createInput2()
            ci.chamferEdgeSets.addEqualDistanceChamferEdgeSet(es, V(0.4), True)
            root.features.chamferFeatures.add(ci).name = 'dowel hole lead-in C0.4'
    body.material = material(des, 'PLA')
    hide_sketches(root)
    rep = report(body)
    if save:
        save_new(doc, name, 'T1 TPU roof: flat PLA strike cap with a payload groove and three dowels into the pedestal')
    return rep


def dowel(c=CAP, p=PED, save=True, name='T37 Cap dowel D5x5', rebuild_from=None):
    """One loose PLA dowel at the 90-degree pin position (insert three, rotated 0/120/240 deg about the impact centre).
    3 mm pressed into the cap, 2 mm into the Ø5.4 x 2.5 pedestal hole; C0.4 at both ends. Print standing up."""
    doc, des, root = open_clear(rebuild_from) if rebuild_from else new_doc()
    dw = c['dowel']
    z_under = Z_DECK + B['h_top'] + B['t_top'] + p['h']
    z_lo = z_under - (dw['L'] - dw['hole_depth'])
    sk = sketch(root, z_lo, 'dowel')
    circle(sk, C[0], C[1] + p['peg_r'], dw['d'])
    extrude(root, sk, dw['L'], NEW, name='dowel D%g x %g' % (dw['d'], dw['L']))
    body = root.bRepBodies.item(0)
    body.name = 'Cap dowel'
    es = adsk.core.ObjectCollection.create()
    for e in body.edges:
        if isinstance(e.geometry, adsk.core.Circle3D):
            es.add(e)
    ci = root.features.chamferFeatures.createInput2()
    ci.chamferEdgeSets.addEqualDistanceChamferEdgeSet(es, V(dw['chamfer']), True)
    root.features.chamferFeatures.add(ci).name = 'dowel ends C%g' % dw['chamfer']
    body.material = material(des, 'PLA')
    hide_sketches(root)
    rep = report(body)
    if save:
        save_new(doc, name, 'T1 TPU roof: loose PLA dowel D5 x 5 locating the cap on the pedestal (3 off)')
    return rep


def place_dowels(name='T37 Cap dowel D5x5'):
    """Insert the three cap dowels into the T1 assembly (0 / 120 / 240 deg about the impact centre)."""
    asm = [d for d in app().documents if d.dataFile and d.dataFile.id == ASM_ID][0]
    asm.activate()
    root = adsk.fusion.Design.cast(asm.products.itemByProductType('DesignProductType')).rootComponent
    for o in list(root.occurrences):
        if o.component.name.startswith('T37 Cap dowel'):
            o.deleteMe()
    df = app().data.findFileById(files_named(name)[0])
    out = []
    for a_ in CAP['dowel']['angles']:                     # the dowel file is modelled at 90 deg
        m = adsk.core.Matrix3D.create()
        m.setToRotation(math.radians(a_ - 90.0), adsk.core.Vector3D.create(0, 0, 1), P(C[0], C[1], 0))
        out.append(root.occurrences.addByInsert(df, m, True).name)
    return out


def place_pedestal(name='T31 TPU pedestal D78x9.5'):
    """Pedestal file has its holes at 90/210/330 deg; turn it -30 deg about the impact centre to meet the cap dowels at 60/180/300."""
    asm = [d for d in app().documents if d.dataFile and d.dataFile.id == ASM_ID][0]
    asm.activate()
    root = adsk.fusion.Design.cast(asm.products.itemByProductType('DesignProductType')).rootComponent
    for o in list(root.occurrences):
        if o.component.name.startswith('T31 TPU pedestal'):
            o.deleteMe()
    m = adsk.core.Matrix3D.create()
    m.setToRotation(math.radians(CAP['dowel']['angles'][0] - 90.0), adsk.core.Vector3D.create(0, 0, 1), P(C[0], C[1], 0))
    return root.occurrences.addByInsert(app().data.findFileById(files_named(name)[0]), m, True).name


# ------------------------------------------------------------------ T33 TPU payload ring
def ring(rg=RING, c=CAP, p=PED, save=True, name='T33 TPU payload ring'):
    """Soft TPU band stretched over the cap edge; its 2 mm lip above the cap keeps the 1 kg payload from sliding
    off on the ramp. Outside the worst-case drop footprint (2 kg, r 29.4 + 8 mm offset = 37.4 < 38)."""
    doc, des, root = new_doc()
    zc = Z_DECK + B['h_top'] + B['t_top'] + p['h']          # cap underside
    sk = sketch(root, zc, 'band')
    circle(sk, C[0], C[1], rg['od']); circle(sk, C[0], C[1], rg['id_band'])
    prof = [q for q in sk.profiles if q.profileLoops.count == 2]
    extrude(root, sk, rg['band_h'], NEW, name='band over the cap edge', profiles=prof)
    sk = sketch(root, zc + c['t'], 'lip')
    circle(sk, C[0], C[1], rg['od']); circle(sk, C[0], C[1], rg['id_lip'])
    prof = [q for q in sk.profiles if q.profileLoops.count == 2]
    extrude(root, sk, rg['lip_h'], NEW, name='payload lip', profiles=prof)
    body = join_all(root, 'one ring')
    body.name = 'TPU payload ring'
    body.material = material(des, 'TPU')
    hide_sketches(root)
    rep = report(body)
    if save:
        save_new(doc, name, 'T1 TPU roof: TPU band over the cap edge with a 2 mm payload lip')
    return rep


# ------------------------------------------------------------------ assembly helpers
def remove(names):
    """Remove our parts from the T1 assembly and delete their files (iteration)."""
    asm = [d for d in app().documents if d.dataFile and d.dataFile.id == ASM_ID][0]
    asm.activate()
    root = adsk.fusion.Design.cast(asm.products.itemByProductType('DesignProductType')).rootComponent
    for o in list(root.occurrences):
        if o.isReferencedComponent and o.documentReference.dataFile.name in names:
            o.deleteMe()
    for n in names:
        drop_file(n)


def insert(names):
    """Insert the named TPU T1 part files into the T1 assembly (identity transform)."""
    asm = [d for d in app().documents if d.dataFile and d.dataFile.id == ASM_ID]
    doc = asm[0] if asm else app().documents.open(app().data.findFileById(ASM_ID), True)
    doc.activate()
    des = adsk.fusion.Design.cast(doc.products.itemByProductType('DesignProductType'))
    root = des.rootComponent
    out = []
    for n in names:
        df = app().data.findFileById(files_named(n)[0])
        have = [o for o in root.occurrences if o.isReferencedComponent and o.documentReference.dataFile.id == df.id]
        if have:
            out.append((n, 'already in'))
            continue
        o = root.occurrences.addByInsert(df, adsk.core.Matrix3D.create(), True)
        out.append((n, o.name))
    return out


# ------------------------------------------------------------------ T16 / T17 side plates (our copies of the Rev G plates)
PLATES = {'L': 'urn:adsk.wipprod:dm.lineage:YOUR_FILE_ID', 'R': 'urn:adsk.wipprod:dm.lineage:YOUR_FILE_ID'}
E_DECK_SLOTS = ((47.85, 11.35, 64.15, 13.65), (95.85, 11.35, 108.15, 13.65))
FLOOR_SLOTS = ((61.85, -21.75, 78.15, -19.05), (83.85, -21.75, 100.15, -19.05))   # P19 floor-plate tabs 16 x 2.4


def obround(sk, x0, y0, x1, y1):
    """Slot x0..x1 by y0..y1 (plate frame) with exact half-round ends in a sketch on the root XY plane."""
    r = (y1 - y0) / 2; yc = (y0 + y1) / 2
    L = sk.sketchCurves.sketchLines; A = sk.sketchCurves.sketchArcs
    L.addByTwoPoints(P(x0 + r, y0), P(x1 - r, y0)); L.addByTwoPoints(P(x1 - r, y1), P(x0 + r, y1))
    A.addByCenterStartSweep(P(x1 - r, yc), P(x1 - r, y0), math.pi)
    A.addByCenterStartSweep(P(x0 + r, yc), P(x0 + r, y1), math.pi)


def _offset_convex(poly, d):
    """Outward offset of a convex polygon (counter-clockwise or clockwise) by d."""
    n = len(poly)
    area = sum(poly[i][0] * poly[(i + 1) % n][1] - poly[(i + 1) % n][0] * poly[i][1] for i in range(n))
    sgn = 1.0 if area > 0 else -1.0
    lines = []
    for i in range(n):
        (x0, y0), (x1, y1) = poly[i], poly[(i + 1) % n]
        L = math.hypot(x1 - x0, y1 - y0); nx, ny = sgn * (y1 - y0) / L, -sgn * (x1 - x0) / L
        lines.append(((x0 + nx * d, y0 + ny * d), (x1 + nx * d, y1 + ny * d)))
    out = []
    for i in range(n):
        (a0, a1), (b0, b1) = lines[i - 1], lines[i]
        dax, day = a1[0] - a0[0], a1[1] - a0[1]; dbx, dby = b1[0] - b0[0], b1[1] - b0[1]
        den = dax * dby - day * dbx
        t = ((b0[0] - a0[0]) * dby - (b0[1] - a0[1]) * dbx) / den
        out.append((a0[0] + t * dax, a0[1] + t * day))
    return out


# outer doublers round the e-deck tab slots (rim 2 mm + core 1.5 mm), drawn clear of the DC-jack hole (94, 23.35) and
# the USB window (X >= 111.7, Z >= 15) on the left plate, the pivot-pin keep-out (32.6, 0) and the wheels (|X| <= 33.6)
DOUBLERS = {
    'L': dict(rim=[[(36.0, 2.0), (76.0, 2.0), (76.0, 30.0), (36.0, 30.0)], [(84.0, 2.0), (124.0, 2.0), (124.0, 12.5), (112.0, 12.5), (110.5, 16.0), (84.0, 16.0)],
                   [(100.5, 10.0), (110.0, 10.0), (110.7, 14.0), (113.6, 29.5), (100.5, 29.5)]],
              core=[[(40.0, 6.0), (70.0, 6.0), (70.0, 25.0), (40.0, 25.0)], [(88.0, 6.5), (110.2, 6.5), (110.2, 15.2), (88.0, 15.2)]]),
    'R': dict(rim=[[(36.0, 2.0), (76.0, 2.0), (76.0, 30.0), (36.0, 30.0)], [(84.0, 2.0), (120.0, 2.0), (120.0, 22.0), (84.0, 22.0)]],
              core=[[(40.0, 6.0), (70.0, 6.0), (70.0, 25.0), (40.0, 25.0)], [(90.0, 6.0), (114.0, 6.0), (114.0, 17.0), (90.0, 17.0)]]),
}


def plate_mod(side, keep_open=('U0',), save=True, long_skid=True, rim_t=2.0, core_t=2.5, skid_rib=2.5, end_hole_d=0.0, roller_boss=(10.0, 3.0),
              rib_out=True, file_name=None, shoe_gap=1.0, rib_lift=0.6, sole_chamfer=0.0, slot_round='obround', slot_h=2.9, slot_ext=0.6,
              floor_slots=True, floor_ext=0.9, doublers=None):
    # defaults = T1 v4 plates (2026-11-01): lifted outer rib, Rev G sharp tab slots filled and recut with half-round ends
    # (e-deck slots 2.9 tall, R1.45, 0.6 longer each end; floor slots R1.35, 0.9 longer each end): the square tab corners
    # (e-deck 2.0 tall, floor 2.4 tall) then clear the round ends by 0.35 / 0.32 mm per end, for FDM slots that print small
    """Fill the styling windows on the load path, lengthen the rear skid foot (BM4 rev 7, R10 run-out), add stepped
    outer doublers round both e-deck tab slots and recut those slots with R1 corners.
    Plate part frame: x = car X, y = car Z, z = thickness (web z 0..3); outward is -z (L) / +z (R)."""
    import sys, importlib
    for pth in SRC_DIRS:
        if pth not in sys.path:
            sys.path.insert(0, pth)
    import styling as ST
    import g17styleG as SG
    importlib.reload(ST)
    fid = files_named(file_name)[0] if file_name else PLATES[side]
    doc = app().documents.open(app().data.findFileById(fid), True)       # see open_clear()
    doc.activate()
    des = adsk.fusion.Design.cast(doc.products.itemByProductType('DesignProductType'))
    root = des.rootComponent
    if file_name:                                         # rebuild: roll back to the Rev G plate (first T1 feature)
        tl = des.timeline
        first = [i for i in range(tl.count) if tl.item(i).name.startswith('T1 ')]
        if first:
            tl.markerPosition = first[0]
            tl.deleteAllAfterMarker()
    body = root.bRepBodies.item(0)
    v0 = body.volume
    old = dict(ST.windows(side))
    names = [n for n in old if n not in keep_open]
    sk = root.sketches.add(root.xYConstructionPlane); sk.name = 'T1 fill windows %s' % ','.join(names)
    for n in names:
        SG.rpoly(sk, _offset_convex(old[n], 1.0), ST.R_WIN)
    SG.extrude(root, sk, JOIN, 'T1 fill load-path windows', dist_mm=3.0, body=body)
    if long_skid:
        sk = root.sketches.add(root.xYConstructionPlane); sk.name = 'T1 long rear skid foot (R10)'
        SG.rpoly(sk, [(8.0, -30.6), (20.0, -30.6), (30.0, -24.4), (40.0, -24.4), (40.0, -22.0), (8.0, -22.0)], [0, 10.0, 10.0, 0, 0, 0])
        SG.extrude(root, sk, JOIN, 'T1 long rear skid foot', dist_mm=3.0, body=body)
    o = -1.0 if side == 'L' else 1.0
    z_out = 0.0 if side == 'L' else 3.0
    if shoe_gap:
        # lowered skid shoe: the sole ahead of the axle comes down to shoe_gap above the floor (Rev G: 3 mm), so the tyres
        # squash only shoe_gap before the skid lands (kit tyre stiffness unknown; the wheel seat yields at about 113 N).
        # Flat from X -3.5 to 17.5 with a 39-degree heel: >= 1.2 mm at the foot of the 15-degree ramp (nose-up pitch about
        # the axle: clearance = 33.6 + x sin15 + z cos15), 3.2 mm at the heel top.
        zs = -(33.6 - shoe_gap)
        shoe = [(-8.0, -29.0), (-7.2, -29.6), (-3.5, zs), (17.5, zs), (25.0, -27.0)]
        sk = root.sketches.add(root.xYConstructionPlane); sk.name = 'T1 lowered skid shoe'
        SG.rpoly(sk, shoe, [0, 0, 4.0, 4.0, 0])
        SG.extrude(root, sk, JOIN, 'T1 lowered skid shoe (%g mm gap)' % shoe_gap, dist_mm=3.0, body=body)
        if sole_chamfer:                                  # chamfer the sole's outer bottom edge: the floor contact moves to the
            body = root.bRepBodies.item(0)                # inner part of the web (the outer face is the highly stressed side)
            es = adsk.core.ObjectCollection.create()
            for e in body.edges:
                q = e.boundingBox
                if abs(q.minPoint.z / MM - z_out) < 1e-3 and abs(q.maxPoint.z / MM - z_out) < 1e-3 and \
                   q.minPoint.y / MM > zs - 0.01 and q.maxPoint.y / MM < zs + 4.01 and q.minPoint.x / MM > -7.6 and q.maxPoint.x / MM < 21.6:
                    es.add(e)                             # sole line, R4 corners and heel line on the outer face
            ci = root.features.chamferFeatures.createInput2()
            ci.chamferEdgeSets.addEqualDistanceChamferEdgeSet(es, V(sole_chamfer), True)
            root.features.chamferFeatures.add(ci).name = 'T1 sole outer chamfer C%g (%d edges)' % (sole_chamfer, es.count)
        if skid_rib:                                      # outer rib = the shoe widened to 5.5 mm under the run-out
            xe = 17.5 + 7.5 * ((-27.2 - zs) / (-27.0 - zs))
            sk = root.sketches.add(plane(root, z_out)); sk.name = 'T1 outer shoe rib'
            if rib_lift:                                  # rib stops rib_lift above the sole: stiffens, carries no floor load
                xe = 21.5
                SG.rpoly(sk, [(6.0, -27.2), (6.0, zs + rib_lift), (17.0, zs + rib_lift), (xe, -27.2)], [0, 0, 3.0, 0])
            else:
                SG.rpoly(sk, [(6.0, -27.2), (6.0, zs), (17.5, zs), (xe, -27.2)], [0, 0, 4.0, 0])
            SG.extrude(root, sk, JOIN, 'T1 outer shoe rib %g mm' % skid_rib, dist_mm=o * skid_rib, body=body)
            body = root.bRepBodies.item(0)
            es = adsk.core.ObjectCollection.create()       # R2 where the rib top and front end meet the web outer face
            for e in body.edges:
                g = e.geometry
                if rib_lift:                              # whole rib outline on the web face (lines and the corner arc)
                    q = e.boundingBox
                    if abs(q.minPoint.z / MM - z_out) < 1e-3 and abs(q.maxPoint.z / MM - z_out) < 1e-3 and \
                       q.minPoint.x / MM > 5.9 and q.maxPoint.x / MM < xe + 0.1 and \
                       q.minPoint.y / MM > zs + rib_lift - 0.1 and q.maxPoint.y / MM < -27.1:
                        es.add(e)
                    continue
                if not isinstance(g, adsk.core.Line3D):
                    continue
                a, c2 = e.startVertex.geometry, e.endVertex.geometry
                if abs(a.z / MM - z_out) > 1e-3 or abs(c2.z / MM - z_out) > 1e-3:
                    continue
                xa, ya, xb, yb = a.x / MM, a.y / MM, c2.x / MM, c2.y / MM
                top = abs(ya + 27.2) < 1e-3 and abs(yb + 27.2) < 1e-3 and min(xa, xb) > 5.9 and max(xa, xb) < xe + 0.1
                end = abs(xa - 6.0) < 1e-3 and abs(xb - 6.0) < 1e-3 and min(ya, yb) > zs - 0.1 and max(ya, yb) < -27.1
                bot = rib_lift and abs(ya - zs - rib_lift) < 1e-3 and abs(yb - zs - rib_lift) < 1e-3
                if top or end or bot:
                    es.add(e)
            fi = root.features.filletFeatures.createInput(); fi.addConstantRadiusEdgeSet(es, V(2.0), True)
            root.features.filletFeatures.add(fi).name = 'T1 shoe rib root R2 (%d edges)' % es.count
    elif skid_rib:                                        # rib over the skid run-out; outer face by default, so every feature
        # added to the plate stands on the outer face and the plate prints flat on its inner face without support
        # (outer: clear of the wheel hub r 26 and the tyre inner face y 54.1; inner: clear of G1 / GR above Z -26.2)
        zr, dr, lab = (z_out, o * skid_rib, 'outer') if rib_out else ((3.0 if side == 'L' else 0.0), -o * skid_rib, 'inner')
        sk = root.sketches.add(plane(root, zr)); sk.name = 'T1 %s skid rib' % lab
        SG.rpoly(sk, [(12.0, -30.6), (32.0, -30.6), (32.0, -27.2), (12.0, -27.2)], [0, 0, 1.5, 1.5])
        SG.extrude(root, sk, JOIN, 'T1 %s skid rib %g mm' % (lab, skid_rib), dist_mm=dr, body=body)
    sk = root.sketches.add(plane(root, z_out)); sk.name = 'T1 doubler rims'
    dbl = doublers or DOUBLERS[side]
    for poly_ in dbl['rim']:
        SG.rpoly(sk, poly_, 4.0)
    SG.extrude(root, sk, JOIN, 'T1 doubler rims %g mm' % rim_t, dist_mm=o * rim_t, body=body)
    sk = root.sketches.add(plane(root, z_out + o * rim_t)); sk.name = 'T1 doubler cores'
    for poly_ in dbl['core']:
        SG.rpoly(sk, poly_, 3.0)
    SG.extrude(root, sk, JOIN, 'T1 doubler cores +%g mm' % core_t, dist_mm=o * core_t, body=body)
    # The Rev G slots are sharp rectangles through the 3 mm web, so a rounded recut alone only removes material and
    # leaves the web corners sharp (v1/v2 did exactly that: only the doublers got R1). Fill them first, then recut.
    sk = root.sketches.add(root.xYConstructionPlane); sk.name = 'T1 e-deck slots filled'
    for (x0, y0, x1, y1) in E_DECK_SLOTS + (FLOOR_SLOTS if floor_slots else ()):
        rect(sk, x0, y0, x1, y1)
    SG.extrude(root, sk, JOIN, 'T1 e-deck slots filled (web)', dist_mm=3.0, body=body)
    body = root.bRepBodies.item(0)
    sk = root.sketches.add(root.xYConstructionPlane); sk.name = 'T1 e-deck slots recut R1'
    for (x0, y0, x1, y1) in E_DECK_SLOTS:
        x0, x1 = x0 - slot_ext, x1 + slot_ext             # slot_ext: room for the square tab corners in round ends
        if slot_h:
            yc = (y0 + y1) / 2; y0, y1 = yc - slot_h / 2, yc + slot_h / 2
        if slot_round == 'obround':                       # exact half-round ends, r = slot height / 2
            obround(sk, x0, y0, x1, y1)
        else:
            SG.rpoly(sk, [(x0, y0), (x1, y0), (x1, y1), (x0, y1)], (y1 - y0) / 2 - 0.01 if slot_round else 1.0)
    for (x0, y0, x1, y1) in FLOOR_SLOTS if floor_slots else ():   # floor-plate tab slots: same fix, half-round ends
        obround(sk, x0 - floor_ext, y0, x1 + floor_ext, y1)
    ef = root.features.extrudeFeatures
    coll = adsk.core.ObjectCollection.create()
    for i in range(sk.profiles.count):
        coll.add(sk.profiles.item(i))
    inp = ef.createInput(coll, CUT); inp.setSymmetricExtent(V(20.0), True); inp.participantBodies = [body]
    ef.add(inp).name = 'T1 e-deck slots recut R1'
    if end_hole_d:                                        # stress-relief holes: each slot ends in a round hole (R1 -> R1.8)
        sk = root.sketches.add(root.xYConstructionPlane); sk.name = 'T1 e-deck slot end holes'
        r_ = end_hole_d / 2
        for (x0, y0, x1, y1) in E_DECK_SLOTS:
            yc = (y0 + y1) / 2
            circle(sk, x0 + r_, yc, end_hole_d); circle(sk, x1 - r_, yc, end_hole_d)
        coll = adsk.core.ObjectCollection.create()
        for i in range(sk.profiles.count):
            coll.add(sk.profiles.item(i))
        inp = ef.createInput(coll, CUT); inp.setSymmetricExtent(V(20.0), True); inp.participantBodies = [body]
        ef.add(inp).name = 'T1 e-deck slot end holes D%g' % end_hole_d
    if roller_boss:                                       # front-roller screw: 3 mm outer boss doubles the hole bearing length
        d_, t_ = roller_boss
        sk = root.sketches.add(plane(root, z_out)); sk.name = 'T1 roller screw boss'
        circle(sk, 125.0, -18.6, d_); circle(sk, 125.0, -18.6, 3.2)
        prof = [q for q in sk.profiles if q.profileLoops.count == 2]
        extrude(root, sk, o * t_, JOIN, body, 'T1 roller screw boss D%g x %g' % (d_, t_), profiles=prof)
    hide_sketches(root)
    tl = des.timeline
    bad = [tl.item(i).name for i in range(tl.count) if tl.item(i).healthState != adsk.fusion.FeatureHealthStates.HealthyFeatureHealthState]
    rep = dict(side=side, filled=names, dV_cm3=round(body.volume - v0, 3), volume_cm3=round(body.volume, 3), unhealthy=bad)
    if save:
        doc.save('T1: load-path windows filled, long rear skid foot, stepped e-deck slot doublers, R1 slots')
    return rep


# ------------------------------------------------------------------ snap pins: positive retention of cap and pedestal (review 4, C1 / O2)
# Fitted only if the lift-and-shake test fails. Two pins at the 60 / 300 degree dowel positions: top 3 mm pressed into the cap's existing Ø5.1 holes,
# shank through the pedestal (T31b, Ø5.2 through) and the beam's top flange (T30, Ø5.3), slotted tip with barbs that snap under the flange.
# During a crush the pins slide down freely: 8 mm hard stop against 11.5 mm of clear interior under the flange below the tip.
PIN = dict(d=5.0, flange_hole=5.3, ped_hole=5.2, cap=3.0, free=0.3, barb_d=5.8, tip_d=4.4, barb_len=3.0, slot_w=1.2, slot_len=12.0, flat=2.2, chamfer=0.4)   # slot: prong strain at the barb shoulder 3 d c / L^2, 1.7 % at 10 long, 1.0 % at 12 (review 5 M2)
PIN_XY = tuple((C[0] + PED['peg_r'] * math.cos(math.radians(a)), C[1] + PED['peg_r'] * math.sin(math.radians(a))) for a in (60.0, 300.0))


def beam_pin_holes(save=False, rim_r=(0.8, 0.5)):
    """Two Ø5.3 holes through the T30 top flange, in the existing part (they sit under the pedestal, so a plain dowel build never sees them)."""
    doc = app().documents.open(app().data.findFileById(FILE_IDS['T30 Strike beam L']), True)
    doc.activate()
    des = adsk.fusion.Design.cast(doc.products.itemByProductType('DesignProductType'))
    root = des.rootComponent
    tl = des.timeline
    for i in range(tl.count):                             # repeatable
        if tl.item(i).name.startswith('T1 snap pin'):
            tl.markerPosition = i
            tl.deleteAllAfterMarker()
            break
    body = root.bRepBodies.item(0)
    v0 = body.volume
    z_top = Z_DECK + B['h_top'] + B['t_top']
    sk = sketch(root, z_top, 'T1 snap pin holes')
    for x, y in PIN_XY:
        circle(sk, x, y, PIN['flange_hole'])
    prof = [q for q in sk.profiles if q.profileLoops.count == 1 and q.areaProperties().area < 1.0]
    extrude(root, sk, -B['t_top'], CUT, body, 'T1 snap pin holes D%g' % PIN['flange_hole'], profiles=prof)
    hide_sketches(root)
    body = root.bRepBodies.item(0)
    for z_, rad in ((z_top, rim_r[0]), (z_top - B['t_top'], rim_r[1])):   # plain holes took 8 + 8 mm from 2.15 to 1.75, peak on the top rim
        es = adsk.core.ObjectCollection.create()
        for e in body.edges:
            g = e.geometry
            if isinstance(g, adsk.core.Circle3D) and abs(g.radius / MM - PIN['flange_hole'] / 2) < 1e-3 and abs(g.center.z / MM - z_) < 1e-3:
                es.add(e)
        fi = root.features.filletFeatures.createInput()
        fi.addConstantRadiusEdgeSet(es, V(rad), False)
        root.features.filletFeatures.add(fi).name = 'T1 snap pin hole rim R%g' % rad
        body = root.bRepBodies.item(0)
    rep = dict(dV_mm3=round((body.volume - v0) * 1000, 1), volume_cm3=round(body.volume, 3), solid=body.isSolid, version=doc.dataFile.versionNumber, modified=doc.isModified)
    if save:
        doc.save('T1: two D5.3 flange holes for the optional snap pins (review 4 O2)')
    return rep


def pedestal_pins(name='T31b TPU pedestal pin holes', save=True):
    """T31 with Ø5.2 through-holes at the two pin positions; the third hole stays a blind dowel hole. Same frame as T31."""
    doc, des, root = new_doc()
    p = PED
    z0 = Z_DECK + B['h_top'] + B['t_top']
    sk = sketch(root, z0, 'pedestal')
    circle(sk, C[0], C[1], p['d'])
    extrude(root, sk, p['h'], NEW, name='pedestal D%g x %g' % (p['d'], p['h']))
    body = root.bRepBodies.item(0)
    body.name = 'TPU pedestal'
    es = adsk.core.ObjectCollection.create()
    for e in body.edges:
        if isinstance(e.geometry, adsk.core.Circle3D) and abs(e.geometry.center.z / MM - z0) < 1e-3:
            es.add(e)
    ci = root.features.chamferFeatures.createInput2()
    ci.chamferEdgeSets.addEqualDistanceChamferEdgeSet(es, V(p['bed_chamfer']), True)
    root.features.chamferFeatures.add(ci).name = 'bed edge C%g' % p['bed_chamfer']
    body = root.bRepBodies.item(0)
    sk = sketch(root, z0 + p['h'], 'pin holes')
    a210 = math.radians(210.0)
    circle(sk, C[0] + p['peg_r'] * math.cos(a210), C[1] + p['peg_r'] * math.sin(a210), CAP['hole_d'])
    holes = [pr for pr in sk.profiles if pr.profileLoops.count == 1 and pr.areaProperties().area < 1.0]
    extrude(root, sk, -CAP['hole_depth'], CUT, body, 'dowel hole', profiles=holes)
    body = root.bRepBodies.item(0)
    sk = sketch(root, z0 + p['h'], 'pin through-holes')
    for a_ in (90.0, 330.0):
        circle(sk, C[0] + p['peg_r'] * math.cos(math.radians(a_)), C[1] + p['peg_r'] * math.sin(math.radians(a_)), PIN['ped_hole'])
    holes = [pr for pr in sk.profiles if pr.profileLoops.count == 1 and pr.areaProperties().area < 1.0]
    extrude(root, sk, -p['h'], CUT, body, 'pin through-holes D%g' % PIN['ped_hole'], profiles=holes)
    body = root.bRepBodies.item(0)
    body.material = material(des, 'TPU')
    hide_sketches(root)
    rep = report(body)
    if save:
        save_new(doc, name, 'T1 TPU roof: T31 with D5.2 through-holes for the optional snap pins; third hole stays a blind dowel hole')
    return rep


def snap_pin(name='T37b Snap pin D5', save=True):
    """Ø5 PLA pin lying along X with its top end at x = 0. Revolved outline, slot along the tip, a flat along one side to stand on the bed.
    Print lying on the flat, the slot plane vertical, so the two prongs stand side by side and flex in the plane of the layers."""
    doc, des, root = new_doc()
    q = PIN
    shoulder = q['cap'] + PED['h'] + B['t_top'] + q['free']
    tip = shoulder + q['barb_len']
    r, rb, rt = q['d'] / 2, q['barb_d'] / 2, q['tip_d'] / 2
    sk = root.sketches.add(root.xYConstructionPlane); sk.name = 'pin outline'
    pts = [(0.0, 0.0), (0.0, r - q['chamfer']), (q['chamfer'], r), (shoulder, r), (shoulder, rb), (tip - 0.3, rt + 0.3 * (rb - rt) / q['barb_len']), (tip, rt), (tip, 0.0)]
    L = sk.sketchCurves.sketchLines
    prev = None
    lines = []
    for k in range(len(pts)):
        a0, a1 = pts[k], pts[(k + 1) % len(pts)]
        lines.append(L.addByTwoPoints(P(*a0), P(*a1)))
    axis = lines[-1]
    prof = sk.profiles.item(0)
    ri = root.features.revolveFeatures.createInput(prof, axis, NEW)
    ri.setAngleExtent(False, adsk.core.ValueInput.createByString('360 deg'))
    root.features.revolveFeatures.add(ri).name = 'pin body'
    body = root.bRepBodies.item(0)
    body.name = 'Snap pin'
    # slot through the tip, normal along Y, with a half-round closed end
    sk = root.sketches.add(root.xZConstructionPlane); sk.name = 'not used'
    sk.deleteMe()
    sk = root.sketches.add(root.xYConstructionPlane); sk.name = 'slot'
    x0, w = tip - q['slot_len'], q['slot_w']
    sk.sketchCurves.sketchLines.addByTwoPoints(P(x0 + w / 2, -w / 2), P(tip + 1.0, -w / 2))
    sk.sketchCurves.sketchLines.addByTwoPoints(P(tip + 1.0, -w / 2), P(tip + 1.0, w / 2))
    sk.sketchCurves.sketchLines.addByTwoPoints(P(tip + 1.0, w / 2), P(x0 + w / 2, w / 2))
    sk.sketchCurves.sketchArcs.addByCenterStartSweep(P(x0 + w / 2, 0.0), P(x0 + w / 2, w / 2), math.pi)
    ef = root.features.extrudeFeatures
    inp = ef.createInput(sk.profiles.item(0), CUT)
    inp.setSymmetricExtent(V(10.0), True)
    inp.participantBodies = [body]
    ef.add(inp).name = 'tip slot'
    body = root.bRepBodies.item(0)
    # flat along the side, for the bed: the plane z = -flat
    pi = root.constructionPlanes.createInput()
    pi.setByOffset(root.xYConstructionPlane, V(-q['flat']))
    pl = root.constructionPlanes.add(pi); pl.isLightBulbOn = False
    sk = root.sketches.add(pl); sk.name = 'bed flat'
    rect(sk, -1.0, -5.0, tip + 1.0, 5.0)
    inp = ef.createInput(sk.profiles.item(0), CUT)
    inp.setDistanceExtent(False, V(-2.0))
    inp.participantBodies = [body]
    ef.add(inp).name = 'bed flat'
    body = root.bRepBodies.item(0)
    body.material = material(des, 'PLA')
    hide_sketches(root)
    rep = report(body)
    if save:
        save_new(doc, name, 'T1 TPU roof: optional PLA snap pin D5 (2 off): cap - T31b - T30 flange, barbs snap under the flange')
    return rep


# ------------------------------------------------------------------ T24 front roller (Ø30 x 8, two 623ZZ) and T35 bearing
PLATE_ROUND = dict(core_top=(0.8, 0.5), core_root=(1.0, 0.8, 0.5), rim_top=(0.5, 0.3), rim_root=(1.0, 0.8, 0.5, 0.3), boss_top=(0.5, 0.3), other=(0.5, 0.3))


def plate_fillets(side, stages=None, radii=PLATE_ROUND):
    """Round the outer-face edges of a side plate: doubler tops and roots, boss tops and roots, the leftover re-entrant edges.
    The inner face stays flat for the bed; tab slots, bores and holes keep their edges. Unsaved: returns what was done."""
    name = 'T16 Side plate L T1' if side == 'L' else 'T17 Side plate R T1'
    doc = app().documents.open(app().data.findFileById(FILE_IDS[name]), True)
    doc.activate()
    root = adsk.fusion.Design.cast(doc.products.itemByProductType('DesignProductType')).rootComponent
    z_web, sg = (0.0, -1.0) if side == 'L' else (3.0, 1.0)            # outer web face, direction out of it
    z_in = 3.0 if side == 'L' else 0.0
    z_rim, z_core = z_web + sg * 2.0, z_web + sg * 4.5
    keep_out = [(x0 - 1.2, y0 - 1.2, x1 + 1.2, y1 + 1.2) for x0, y0, x1, y1 in E_DECK_SLOTS + FLOOR_SLOTS]
    def box(e):
        q = e.boundingBox
        return q.minPoint.x / MM, q.minPoint.y / MM, q.minPoint.z / MM, q.maxPoint.x / MM, q.maxPoint.y / MM, q.maxPoint.z / MM
    def at(e, z):
        q = box(e)
        return abs(q[2] - z) < 1e-3 and abs(q[5] - z) < 1e-3
    def in_slot(e):
        q = box(e)
        return any(q[0] > a0 and q[1] > b0 and q[3] < a1 and q[4] < b1 for a0, b0, a1, b1 in keep_out)
    def small_hole(e):
        g = e.geometry
        return isinstance(g, adsk.core.Circle3D) and (g.radius / MM < 3.4 or abs(g.radius / MM - 6.525) < 0.2)
    def comps(edges):
        groups, left = [], list(edges)
        while left:
            grp, frontier = [left.pop()], True
            while frontier:
                frontier = False
                vs = {v.tempId for e in grp for v in (e.startVertex, e.endVertex) if v}
                for e in list(left):
                    if {v.tempId for v in (e.startVertex, e.endVertex) if v} & vs:
                        grp.append(e); left.remove(e); frontier = True
            groups.append(grp)
        return groups
    plan = (('core top', lambda b: [e for e in convex_edges(b) if at(e, z_core) and not in_slot(e)], radii['core_top']),
            ('core root', lambda b: [e for e in concave_edges(b, 5.0) if at(e, z_rim)], radii['core_root']),
            ('rim top', lambda b: [e for e in convex_edges(b) if at(e, z_rim) and not in_slot(e) and not small_hole(e)], radii['rim_top']),
            ('rim and boss root', lambda b: [e for e in concave_edges(b, 5.0) if at(e, z_web)], radii['rim_root']),
            ('boss top', lambda b: [e for e in convex_edges(b) if (abs(box(e)[2] - box(e)[5]) < 1e-3) and sg * (box(e)[2] - z_web) > 0.1 and not at(e, z_core) and not at(e, z_rim) and not small_hole(e)], radii['boss_top']),
            ('other re-entrant', lambda b: [e for e in concave_edges(b, 5.0) if not at(e, z_in)], radii['other']))
    notes = []
    for label, pick, rads in plan:
        if stages and label not in stages:
            continue
        failed = set()
        for _ in range(60):
            body = root.bRepBodies.item(0)
            todo = []
            for g in comps(pick(body)):
                key = tuple(round(min(box(e)[k] for e in g), 1) for k in (0, 1, 2)) + tuple(round(max(box(e)[k] for e in g), 1) for k in (3, 4, 5))
                if key not in failed:
                    todo.append((key, g))
            if not todo:
                break
            key, grp = todo[0]
            length = sum(e.length for e in grp) / MM
            for rad in rads:
                es = adsk.core.ObjectCollection.create()
                for e in grp:
                    es.add(e)
                fi = root.features.filletFeatures.createInput()
                fi.addConstantRadiusEdgeSet(es, V(rad), True)
                try:
                    root.features.filletFeatures.add(fi).name = '%s R%g' % (label, rad)
                    notes.append('%s: R%g, %d edges, %.0f mm at %s' % (label, rad, len(grp), length, key[:2]))
                    break
                except RuntimeError:
                    continue
            else:
                failed.add(key)
                notes.append('%s NOT DONE: %d edges, %.0f mm, bbox %s' % (label, len(grp), length, key))
    return notes


# ------------------------------------------------------------------ T16 / T17 restyle (2026-11-02, user: "too ugly", wiring port)
# One swept belt closes both e-deck tab slots from outside, one tapered rail doubles the top chord, both 3 mm proud; the same on both
# plates. Every window stands on the web, 2 mm clear of belt and rail (R1 root + R0.8 window edge). Screening: plate_skin.py rounds 1-6.
# belt rear end buried in the spine, so the spine's rear edge runs straight from below L2 to the rail
SKIN_BELT = ([(40.9, 2.16), (124.5, 6.8), (126.0, 10.5), (110.5, 15.3), (94.0, 15.7), (47.2, 23.5)], [0.0, 3.0, 2.5, 40.0, 40.0, 0.0])
# leaned spine (x rear, x front at z0, z0, z1), 5 mm wide, proud like the belt: without it the panel X 35-45 buckled at 2.12 (old doubler 2.97).
# Outside the tyre radius (r 33.63) by 4 mm, and everything proud stops at |Y| 49.65 against the tyre's inner face at Y 54.1; clear of the pin boss (32.6, 0) R4.5 by 2 mm, of the port by 2.2 mm
SKIN_SPINE = (34.34, 39.34, -17.5, 44.0)
SKIN_RAIL = ([(-20.0, 50.0), (0.0, 43.0), (78.0, 43.0), (98.0, 50.0)], [1.5, 40.0, 40.0, 1.5])
# U1 ends at X 8.5 at its top: the loaded strip starts at X 4 and the foot ends at X 18, so a window further forward stands in the rear load
# path. Front edge at X 16.5 read 1.12 at radial 8 mm back on the fine mesh; this one reads as if U1 were filled (plate_u1.py, fea/plateL_u1*.json)
SKIN_U1 = ([(-12.0, 18.5), (2.0, 18.5), (8.5, 41.0), (-5.5, 41.0)], 4.0)
# right plate: the same front window as the left plate's USB window. A window up to Z 41 here read 1.36 at the front tab-slot end, on the fine mesh
SKIN_U5 = ([(111.7356, 15.0), (132.75, 15.0), (136.7644, 29.0), (115.75, 29.0)], [6.0, 4.0, 4.0, 4.0])
SKIN_PORT = (64.0, 31.5, 16.0)                            # wiring port: the switch connector pulls out through it, also on the right for looks
SKIN_DC = (94.0, 23.35, 11.2)
SLOT_DEPTH = 3.5                                          # blind e-deck slots: tab 3.0 + 0.5, the belt closes them on the outside


def skin_l2(xr=38.0, xf=64.0, gap=2.0):
    """Lower window L2: leaned sides, top edge parallel to the belt's bottom edge and gap below it."""
    (x0, z0), (x1, z1) = SKIN_BELT[0][0], SKIN_BELT[0][1]
    lean = 0.28675
    belt = lambda x: z0 + (z1 - z0) * (x - x0) / (x1 - x0) - gap
    def top(x_ref):
        z = 0.0
        for _ in range(20):
            z = belt(x_ref + (z + 14.5) * lean)
        return (x_ref + (z + 14.5) * lean, z)
    return [(xr, -14.5), (xf, -14.5), top(xf), top(xr)]


def plate_restyle(side, l2_rear=42.2, l2=True, port_d=None, strut=SKIN_SPINE, extra_circles=(), rail=SKIN_RAIL, belt=SKIN_BELT, foot=None):
    """Replace the stepped doublers, slot recut and all later features of T16 / T17 by the restyled skin. Unsaved; repeatable."""
    import sys, importlib
    for pth in SRC_DIRS:
        if pth not in sys.path:
            sys.path.insert(0, pth)
    import styling as ST
    import g17styleG as SG
    importlib.reload(ST)
    name = 'T16 Side plate L T1' if side == 'L' else 'T17 Side plate R T1'
    doc = app().documents.open(app().data.findFileById(FILE_IDS[name]), True)
    doc.activate()
    des = adsk.fusion.Design.cast(doc.products.itemByProductType('DesignProductType'))
    root = des.rootComponent
    tl = des.timeline
    keep = [i for i in range(tl.count) if tl.item(i).name.startswith('T1 shoe rib root')]
    tl.markerPosition = keep[0] + 1
    tl.deleteAllAfterMarker()
    body = root.bRepBodies.item(0)
    o = -1.0 if side == 'L' else 1.0
    z_out, z_in = (0.0, 3.0) if side == 'L' else (3.0, 0.0)
    # slots filled (they get half-round ends again, the e-deck ones blind); the USB window filled for its new R6 corner
    sk = root.sketches.add(root.xYConstructionPlane); sk.name = 'T1 skin fills'
    for (x0, y0, x1, y1) in E_DECK_SLOTS + FLOOR_SLOTS:
        rect(sk, x0, y0, x1, y1)
    if side == 'L':
        SG.rpoly(sk, _offset_convex(ST.usb_window(), 1.0), ST.R_WIN)
    SG.extrude(root, sk, JOIN, 'T1 skin fills (web)', dist_mm=3.0, body=body)
    body = root.bRepBodies.item(0)
    # belt and rail. The rail starts inside the web so that it swallows the Rev G 0.8 chamfer along the plate's top edge
    sk = root.sketches.add(plane(root, z_out)); sk.name = 'T1 belt'
    SG.rpoly(sk, belt[0], belt[1])
    SG.extrude(root, sk, JOIN, 'T1 belt 3 mm', dist_mm=o * 3.0, body=body)
    sk = root.sketches.add(plane(root, z_out - o)); sk.name = 'T1 top rail'
    SG.rpoly(sk, rail[0], rail[1])
    SG.extrude(root, sk, JOIN, 'T1 top rail 3 mm', dist_mm=o * 4.0, body=body)
    if strut:
        (xs0, xs1, zs0, zs1) = strut
        lean = 0.28675
        pts = [(xs0, zs0), (xs1, zs0), (xs1 + (zs1 - zs0) * lean, zs1), (xs0 + (zs1 - zs0) * lean, zs1)]
        sk = root.sketches.add(plane(root, z_out)); sk.name = 'T1 spine'
        SG.rpoly(sk, pts, [2.5, 2.5, 0.0, 0.0])
        SG.extrude(root, sk, JOIN, 'T1 spine 3 mm', dist_mm=o * 3.0, body=body)
    if foot:                                              # review 6 F2: (points, radii) between the outer shoe rib and the bearing boss, flush with both
        sk = root.sketches.add(plane(root, z_out)); sk.name = 'T1 foot web'
        SG.rpoly(sk, foot[0], foot[1])
        SG.extrude(root, sk, JOIN, 'T1 foot web 2.5 mm', dist_mm=o * 2.5, body=body)
    body = root.bRepBodies.item(0)
    # windows through the web
    old = dict(ST.windows(side))
    sk = root.sketches.add(root.xYConstructionPlane); sk.name = 'T1 skin windows'
    SG.rpoly(sk, old['L1'], ST.R_WIN)
    if l2:
        SG.rpoly(sk, skin_l2(xr=l2_rear), ST.R_WIN)
    SG.rpoly(sk, *SKIN_U1)
    if side == 'L':
        SG.rpoly(sk, ST.usb_window(), [6.0, 4.0, 4.0, 4.0])
    else:
        SG.rpoly(sk, *SKIN_U5)
        x, y, d = SKIN_DC                                 # same hole as the left plate's DC jack, no jack here: mirrors the look, relieves the front slot end
        circle(sk, x, y, d)
    x, y, d = SKIN_PORT
    circle(sk, x, y, port_d or d)
    for x, y, d in extra_circles:
        circle(sk, x, y, d)
    SG.extrude(root, sk, CUT, 'T1 skin windows', all_sym=True, body=body)
    body = root.bRepBodies.item(0)
    # floor slots through, half-round ends; e-deck slots blind from the inner face
    sk = root.sketches.add(root.xYConstructionPlane); sk.name = 'T1 floor slots'
    for (x0, y0, x1, y1) in FLOOR_SLOTS:
        obround(sk, x0 - 0.9, y0, x1 + 0.9, y1)
    SG.extrude(root, sk, CUT, 'T1 floor slots', all_sym=True, body=body)
    body = root.bRepBodies.item(0)
    sk = root.sketches.add(plane(root, z_in)) if z_in else root.sketches.add(root.xYConstructionPlane)
    sk.name = 'T1 blind e-deck slots'
    for (x0, y0, x1, y1) in E_DECK_SLOTS:
        yc = (y0 + y1) / 2
        obround(sk, x0 - 0.6, yc - 1.45, x1 + 0.6, yc + 1.45)
    SG.extrude(root, sk, CUT, 'T1 blind e-deck slots %g deep' % SLOT_DEPTH, dist_mm=o * SLOT_DEPTH, body=body)
    body = root.bRepBodies.item(0)
    # front-roller screw boss, as before
    sk = root.sketches.add(plane(root, z_out)); sk.name = 'T1 roller screw boss'
    circle(sk, 125.0, -18.6, 10.0); circle(sk, 125.0, -18.6, 3.2)
    prof = [q for q in sk.profiles if q.profileLoops.count == 2]
    extrude(root, sk, o * 3.0, JOIN, body, 'T1 roller screw boss D10 x 3', profiles=prof)
    hide_sketches(root)
    body = root.bRepBodies.item(0)
    bad = [tl.item(i).name for i in range(tl.count) if tl.item(i).healthState != adsk.fusion.FeatureHealthStates.HealthyFeatureHealthState]
    return dict(side=side, volume_cm3=round(body.volume, 3), solid=body.isSolid, bodies=root.bRepBodies.count, unhealthy=bad, timeline=tl.count)


def skin_fillets(side, root_r=(1.0, 0.8, 0.5, 0.3), top_r=(0.8, 0.5, 0.3), window_r=(0.8, 0.5), boss_r=(0.5, 0.3), other_r=(0.5, 0.3, 0.2, 0.1), port_d=None, l2=True, l2_rear=42.2, extra_circles=(), junction_r=(2.5, 2.0, 1.5, 1.0, 0.5)):
    """Round the restyled plate's outer face: belt / rail / boss roots, belt and rail tops, new window edges, boss tops, every re-entrant edge.
    The inner face stays flat for the bed; slots, bores and small holes keep their edges. Unsaved: returns what was done."""
    import sys
    for pth in SRC_DIRS[:1]:
        if pth not in sys.path:
            sys.path.insert(0, pth)
    import styling as ST
    name = 'T16 Side plate L T1' if side == 'L' else 'T17 Side plate R T1'
    doc = app().documents.open(app().data.findFileById(FILE_IDS[name]), True)
    doc.activate()
    root = adsk.fusion.Design.cast(doc.products.itemByProductType('DesignProductType')).rootComponent
    z_web, sg = (0.0, -1.0) if side == 'L' else (3.0, 1.0)
    z_in = 3.0 if side == 'L' else 0.0
    z_top = z_web + sg * 3.0
    def bb(pts, pad=0.3):
        xs, ys = [p[0] for p in pts], [p[1] for p in pts]
        return (min(xs) - pad, min(ys) - pad, max(xs) + pad, max(ys) + pad)
    x, y, d = SKIN_PORT
    d = port_d or d
    win = [bb(dict(ST.windows(side))['L1']), bb(SKIN_U1[0]), bb(ST.usb_window() if side == 'L' else SKIN_U5[0]), (x - d / 2 - 0.3, y - d / 2 - 0.3, x + d / 2 + 0.3, y + d / 2 + 0.3)]
    if l2:
        win.append(bb(skin_l2(xr=l2_rear)))
    if side == 'R':
        cx, cy, cd = SKIN_DC
        win.append((cx - cd / 2 - 0.3, cy - cd / 2 - 0.3, cx + cd / 2 + 0.3, cy + cd / 2 + 0.3))
    for cx, cy, cd in extra_circles:
        win.append((cx - cd / 2 - 0.3, cy - cd / 2 - 0.3, cx + cd / 2 + 0.3, cy + cd / 2 + 0.3))
    def box(e):
        q = e.boundingBox
        return q.minPoint.x / MM, q.minPoint.y / MM, q.minPoint.z / MM, q.maxPoint.x / MM, q.maxPoint.y / MM, q.maxPoint.z / MM
    def at(e, z):
        q = box(e)
        return abs(q[2] - z) < 1e-3 and abs(q[5] - z) < 1e-3
    def in_win(e):
        q = box(e)
        return any(q[0] > a0 and q[1] > b0 and q[3] < a1 and q[4] < b1 for a0, b0, a1, b1 in win)
    def small_hole(e):
        g = e.geometry
        return isinstance(g, adsk.core.Circle3D) and (g.radius / MM < 3.4 or abs(g.radius / MM - 6.525) < 0.2)
    def comps(edges):
        groups, left = [], list(edges)
        while left:
            grp, frontier = [left.pop()], True
            while frontier:
                frontier = False
                vs = {v.tempId for e in grp for v in (e.startVertex, e.endVertex) if v}
                for e in list(left):
                    if {v.tempId for v in (e.startVertex, e.endVertex) if v} & vs:
                        grp.append(e); left.remove(e); frontier = True
            groups.append(grp)
        return groups
    def junction(e):                                      # plan-view corner where belt, spine and rail meet: an edge along the thickness
        q = box(e)
        return abs(q[3] - q[0]) < 1e-3 and abs(q[4] - q[1]) < 1e-3 and abs(q[5] - q[2]) > 1.0
    plan = (('junction', lambda b: [e for e in concave_edges(b, 5.0) if junction(e)], junction_r),
            ('root', lambda b: [e for e in concave_edges(b, 5.0) if at(e, z_web)], root_r),
            ('top', lambda b: [e for e in convex_edges(b) if at(e, z_top) and not small_hole(e)], top_r),
            ('window edge', lambda b: [e for e in convex_edges(b) if at(e, z_web) and in_win(e)], window_r),
            ('boss top', lambda b: [e for e in convex_edges(b) if (abs(box(e)[2] - box(e)[5]) < 1e-3) and sg * (box(e)[2] - z_web) > 0.1 and not at(e, z_top) and not small_hole(e)], boss_r),
            ('other re-entrant', lambda b: [e for e in concave_edges(b, 5.0) if not at(e, z_in)], other_r))
    notes = []
    for label, pick, rads in plan:
        failed = set()
        for _ in range(60):
            body = root.bRepBodies.item(0)
            todo = []
            for g in comps(pick(body)):
                key = tuple(round(min(box(e)[k] for e in g), 1) for k in (0, 1, 2)) + tuple(round(max(box(e)[k] for e in g), 1) for k in (3, 4, 5))
                if key not in failed:
                    todo.append((key, g))
            if not todo:
                break
            key, grp = todo[0]
            length = sum(e.length for e in grp) / MM
            for rad in rads:
                es = adsk.core.ObjectCollection.create()
                for e in grp:
                    es.add(e)
                fi = root.features.filletFeatures.createInput()
                fi.addConstantRadiusEdgeSet(es, V(rad), True)
                try:
                    root.features.filletFeatures.add(fi).name = '%s R%g' % (label, rad)
                    notes.append('%s: R%g, %d edges, %.0f mm at %s' % (label, rad, len(grp), length, key[:2]))
                    break
                except RuntimeError:
                    continue
            else:
                failed.add(key)
                notes.append('%s NOT DONE: %d edges, %.0f mm, bbox %s' % (label, len(grp), length, key))
    body = root.bRepBodies.item(0)
    return dict(notes=notes, left_concave=len(concave_edges(body, 5.0)), volume_cm3=round(body.volume, 3), solid=body.isSolid)


def export_plates_car(ver, tags=('T16', 'T17')):
    """Export T16 / T17 in car coordinates for fea_t1.py: fea/<tag>_<ver>_car.step (occurrence transforms from the assembly)."""
    P_ = os.path.join(HERE, 'out', 'fea', '')
    tbm = adsk.fusion.TemporaryBRepManager.get()
    asm = [d for d in app().documents if d.name == 'G17 T1 TPU Racer Assembly'][0]
    aroot = adsk.fusion.Design.cast(asm.products.itemByProductType('DesignProductType')).rootComponent
    out, bodies = [], {}
    for tag in tags:
        nm = 'T16 Side plate L T1' if tag == 'T16' else 'T17 Side plate R T1'
        d = app().documents.open(app().data.findFileById(FILE_IDS[nm]), True)
        b = adsk.fusion.Design.cast(d.products.itemByProductType('DesignProductType')).rootComponent.bRepBodies.item(0)
        c = tbm.copy(b)
        tbm.transform(c, aroot.occurrences.itemByName(nm + ':1').transform2)
        q = c.boundingBox
        out.append((tag, [round(t / MM, 2) for t in (q.minPoint.x, q.minPoint.y, q.minPoint.z, q.maxPoint.x, q.maxPoint.y, q.maxPoint.z)], round(c.volume, 3)))
        bodies[tag] = c
    tmp = app().documents.add(adsk.core.DocumentTypes.FusionDesignDocumentType)
    td = adsk.fusion.Design.cast(app().activeProduct)
    td.designType = adsk.fusion.DesignTypes.DirectDesignType
    for tag, b in bodies.items():
        for x in list(td.rootComponent.bRepBodies):
            x.deleteMe()
        td.rootComponent.bRepBodies.add(b)
        em = td.exportManager
        em.execute(em.createSTEPExportOptions(P_ + '%s_%s_car.step' % (tag, ver), td.rootComponent))
    tmp.close(False)
    return out


ROLLER = dict(x=125.0, z=-18.6, d=30.0, y=(35.7, 42.7), bore=10.0, chamfer=(0.6, 0.3))
# y: the roller is 7 mm wide between the two 623ZZ (35.2..43.2), so each bearing stands 0.5 mm proud of the roller face
# and only a bearing (r <= 5), never the Ø30 roller face, can touch the plate or the floor ear (0.45 mm gaps).
# chamfer: outer tread edges, bore mouths (press-in lead)


def roller(r=ROLLER, save=True, name='T24b Front roller D30 623ZZ', rebuild_from=None):
    """Bare PLA roller for the LEFT side (insert the same file rotated 180 deg about the vertical axis through
    X 125 for the right side). Through bore Ø10 holds two 623ZZ side by side; the roller is 1 mm narrower than the
    bearing pair, so only a bearing, never the roller face, can touch the plate or the floor ear."""
    doc, des, root = open_clear(rebuild_from) if rebuild_from else new_doc()
    y0, y1 = r['y']
    pi = root.constructionPlanes.createInput(); pi.setByOffset(root.xZConstructionPlane, V(y0))
    pl = root.constructionPlanes.add(pi); pl.isLightBulbOn = False
    sk = root.sketches.add(pl); sk.name = 'roller'
    c0 = sk.modelToSketchSpace(P(r['x'], y0, r['z']))
    sk.sketchCurves.sketchCircles.addByCenterRadius(c0, r['d'] / 2 * MM)
    sk.sketchCurves.sketchCircles.addByCenterRadius(c0, r['bore'] / 2 * MM)
    prof = [q for q in sk.profiles if q.profileLoops.count == 2]
    ef = root.features.extrudeFeatures
    inp = ef.createInput(prof[0], NEW)
    inp.setDistanceExtent(False, V(y1 - y0))
    f = ef.add(inp)
    body = f.bodies.item(0)
    bb = body.boundingBox
    if bb.maxPoint.y / MM < y1 - 0.01:                    # plane normal points to -Y: extrude the other way
        f.deleteMe()
        inp = ef.createInput(prof[0], NEW); inp.setDistanceExtent(False, V(-(y1 - y0))); f = ef.add(inp)
        body = f.bodies.item(0)
    f.name = 'roller D%g x %g' % (r['d'], y1 - y0)
    body.name = 'Front roller'
    if r.get('chamfer'):
        for rad, cd in ((r['d'] / 2, r['chamfer'][0]), (r['bore'] / 2, r['chamfer'][1])):
            es = adsk.core.ObjectCollection.create()
            for e in body.edges:
                g = e.geometry
                if isinstance(g, adsk.core.Circle3D) and abs(g.radius / MM - rad) < 1e-3:
                    es.add(e)
            ci = root.features.chamferFeatures.createInput2()
            ci.chamferEdgeSets.addEqualDistanceChamferEdgeSet(es, V(cd), True)
            root.features.chamferFeatures.add(ci).name = 'C%g on R%g edges' % (cd, rad)
    body.material = material(des, 'PLA')
    hide_sketches(root)
    rep = report(body)
    if save:
        save_new(doc, name, 'T1 TPU roof: bare PLA front roller D30 x 7 on two 623ZZ (3x10x4), M3x20 thread-forming through the plate boss')
    return rep


def bearing623(save=True, name='T35 Bearing 623ZZ 3x10x4'):
    """Envelope of a 623ZZ (3 x 10 x 4) at the origin, axis Y, faces at y = 0 and y = 4."""
    doc, des, root = new_doc()
    sk = root.sketches.add(root.xZConstructionPlane); sk.name = 'bearing'
    c0 = sk.modelToSketchSpace(P(0, 0, 0))
    sk.sketchCurves.sketchCircles.addByCenterRadius(c0, 0.5); sk.sketchCurves.sketchCircles.addByCenterRadius(c0, 0.15)
    prof = [q for q in sk.profiles if q.profileLoops.count == 2]
    ef = root.features.extrudeFeatures
    inp = ef.createInput(prof[0], NEW); inp.setDistanceExtent(False, V(4.0)); f = ef.add(inp)
    body = f.bodies.item(0)
    if body.boundingBox.maxPoint.y < 0.39:
        f.deleteMe(); inp = ef.createInput(prof[0], NEW); inp.setDistanceExtent(False, V(-4.0)); f = ef.add(inp); body = f.bodies.item(0)
    body.name = '623ZZ'
    m = des.materials.itemByName('Steel')
    if not m:
        lib = [l for l in app().materialLibraries if l.name == 'Fusion Material Library'][0]
        m = des.materials.addByCopy([x for x in lib.materials if x.name == 'Steel'][0], 'Steel')
    body.material = m
    hide_sketches(root)
    rep = report(body)
    if save:
        save_new(doc, name, '623ZZ deep-groove ball bearing envelope (3 x 10 x 4), 4 off for the front rollers')
    return rep


def place_rollers():
    """Swap the old rollers / 683ZZ bearings in the T1 assembly for T24b + four 623ZZ."""
    asm = [d for d in app().documents if d.dataFile and d.dataFile.id == ASM_ID][0]
    asm.activate()
    des = adsk.fusion.Design.cast(asm.products.itemByProductType('DesignProductType'))
    root = des.rootComponent
    gone = []
    for o in list(root.occurrences):
        n = o.component.name
        if n.startswith('T24 Front roller 623ZZ') or n.startswith('B02 Bearing 683ZZ'):
            gone.append(o.name); o.deleteMe()
    rf = app().data.findFileById(files_named('T24b Front roller D30 623ZZ')[0])
    bf = app().data.findFileById(files_named('T35 Bearing 623ZZ 3x10x4')[0])
    root.occurrences.addByInsert(rf, adsk.core.Matrix3D.create(), True)
    rot = adsk.core.Matrix3D.create()
    rot.setToRotation(math.pi, adsk.core.Vector3D.create(0, 0, 1), P(ROLLER['x'], 0, 0))
    root.occurrences.addByInsert(rf, rot, True)
    for yb in (35.2, 39.2, -39.2, -43.2):
        m = adsk.core.Matrix3D.create()
        m.translation = adsk.core.Vector3D.create(ROLLER['x'] * MM, yb * MM, ROLLER['z'] * MM)
        root.occurrences.addByInsert(bf, m, True)
    return gone


def roller_screw(save=True, name='T36 Roller screw M3x20'):
    """LEFT-side envelope (insert rotated 180 deg about X 125 for the right): socket head Ø5.5 x 3 on the 3 mm plate
    boss (outer face y 49.65), shank Ø3 through plate, two 623ZZ and into the floor-plate ear (thread-forming, tip y 29.65),
    as the Rev G M3x16 did before the boss; the roller axle is supported at both ends."""
    doc, des, root = new_doc()
    x, z = ROLLER['x'], ROLLER['z']
    parts = [(49.65, 52.65, 5.5), (29.65, 49.65, 3.0)]
    for y0, y1, d in parts:
        pi = root.constructionPlanes.createInput(); pi.setByOffset(root.xZConstructionPlane, V(y0))
        pl = root.constructionPlanes.add(pi); pl.isLightBulbOn = False
        sk = root.sketches.add(pl)
        sk.sketchCurves.sketchCircles.addByCenterRadius(sk.modelToSketchSpace(P(x, y0, z)), d / 2 * MM)
        ef = root.features.extrudeFeatures
        inp = ef.createInput(sk.profiles.item(0), NEW); inp.setDistanceExtent(False, V(y1 - y0)); f = ef.add(inp)
        if f.bodies.item(0).boundingBox.maxPoint.y / MM < y1 - 0.01:
            f.deleteMe(); inp = ef.createInput(sk.profiles.item(0), NEW); inp.setDistanceExtent(False, V(-(y1 - y0))); ef.add(inp)
    body = join_all(root, 'screw')
    body.name = 'M3x20 thread-forming'
    m = des.materials.itemByName('Steel')
    if not m:
        lib = [l for l in app().materialLibraries if l.name == 'Fusion Material Library'][0]
        m = des.materials.addByCopy([q for q in lib.materials if q.name == 'Steel'][0], 'Steel')
    body.material = m
    hide_sketches(root)
    rep = report(body)
    if save:
        save_new(doc, name, 'Front roller axle: M3x20 thread-forming socket head through the plate boss and two 623ZZ into the floor ear')
    return rep


def place_roller_screws():
    asm = [d for d in app().documents if d.dataFile and d.dataFile.id == ASM_ID][0]
    asm.activate()
    root = adsk.fusion.Design.cast(asm.products.itemByProductType('DesignProductType')).rootComponent
    gone = []
    for o in list(root.occurrences):
        if o.component.name.startswith(('H05 Roller screw', 'T36 Roller screw')):
            gone.append(o.name); o.deleteMe()
    sf = app().data.findFileById(files_named('T36 Roller screw M3x20')[0])
    root.occurrences.addByInsert(sf, adsk.core.Matrix3D.create(), True)
    rot = adsk.core.Matrix3D.create()
    rot.setToRotation(math.pi, adsk.core.Vector3D.create(0, 0, 1), P(ROLLER['x'], 0, 0))
    root.occurrences.addByInsert(sf, rot, True)
    return gone

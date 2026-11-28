"""Rev F (2026-09-29) - "simplest effective" pass on the team master  ME371_GroupProject / Final Project.
Every change is either a new, named feature at the end of a part's own timeline or the deletion of a feature/part that no longer
does anything, so each change can be read, edited or rolled back in that part document.

    import g17optF as F
    F.dry_run()              # counts the faces every edit would touch, changes nothing
    F.apply(['P08', ...])    # edits and saves the listed part files (skips files someone else has open)

Changes
  FDM clearances (offset faces, holes enlarged): sleeve hex 11.25 -> 11.5 AF, carrier/spacer hex 6.5 -> 6.6 AF, gear bores 7.5 -> 7.8,
      idler 3.2 -> 3.4, fork rail bores 3.2 -> 3.4, dowel press bores 2.9 -> 3.0, cluster pivot holes in the plates 3.1 -> 3.3,
      cam slots 3.3 -> 3.5 wide.
  P01: the 0.4 mm motor-side boss is deleted, so the 47T face prints flat on the bed.
  M01: the last M2 tap drill (and the construction planes left over from both) is deleted - wheels are pressed on.
  P21: 3 transverse ribs (x 28 / 48 / 80, 2.4 thick, fish-belly, up to 14 deep) and 2 longitudinal ribs (y -2 / 12, x 49-79, 12 deep)
      under the TPU pad; they stay clear of the L298N heat sink (x 52-72, y 1-9), the cam, the middle plate and the clamp-ring screws.
  Assembly: P25 UNO hood (and its 2 screws) removed; P26 clamp ring stays (see the Rev F notes in design/README.md)."""
import adsk.core, adsk.fusion, math, json, time
import g17lib as G

PROJECT = 'ME371_GroupProject'
PARTS_PATH = ('Final Project', 'Parts')
MM = 0.1


def _folder(path):
    proj = [p for p in G.app().data.dataProjects if p.name == PROJECT][0]
    f = proj.rootFolder
    for n in path: f = [x for x in f.dataFolders if x.name == n][0]
    return f


def part_file(prefix):
    fs = [d for d in _folder(PARTS_PATH).dataFiles if d.name.startswith(prefix + ' ')]
    if len(fs) != 1: raise RuntimeError('%s: %d files' % (prefix, len(fs)))
    return fs[0]


# ---------------------------------------------------------------- face selectors (part coordinates)
def _normal(f):
    p = f.pointOnFace; ok, n = f.evaluator.getNormalAtPoint(p)
    return p, n


def inner_cyl(comp, r_mm, axis=None, at=None, tol=0.02, at_tol=0.3):
    """Cylindrical faces of radius r whose normal points at their own axis (the inside of a hole)."""
    out = []
    for b in comp.bRepBodies:
        for f in b.faces:
            g = f.geometry
            if g.surfaceType != adsk.core.SurfaceTypes.CylinderSurfaceType or abs(g.radius / MM - r_mm) > tol: continue
            ax, o = g.axis, g.origin
            if axis and abs(abs(ax.x * axis[0] + ax.y * axis[1] + ax.z * axis[2]) - 1.0) > 1e-3: continue
            if at is not None and (abs(o.x / MM - at[0]) > at_tol or abs(o.y / MM - at[1]) > at_tol): continue
            p, n = _normal(f)
            v = adsk.core.Vector3D.create(p.x - o.x, p.y - o.y, p.z - o.z); t = v.dotProduct(ax)
            v = adsk.core.Vector3D.create(v.x - t * ax.x, v.y - t * ax.y, v.z - t * ax.z)
            if n.dotProduct(v) < 0: out.append(f)
    return out


def inner_hex(comp, af_mm, tol=0.02):
    """The six side faces of a hexagonal bore about the local z axis (normals pointing at the axis)."""
    out = []
    for b in comp.bRepBodies:
        for f in b.faces:
            if f.geometry.surfaceType != adsk.core.SurfaceTypes.PlaneSurfaceType: continue
            p, n = _normal(f)
            if abs(n.z) > 1e-3: continue
            d = (p.x * n.x + p.y * n.y) / MM
            if d < 0 and abs(-d - af_mm / 2.0) < tol: out.append(f)
    return out


def slot_walls(comp, r_in=11.5, r_out=24.5):
    """Every vertical face of the P12 disc that lies in the slot annulus (both walls and the end arcs of both slots)."""
    out = []
    for b in comp.bRepBodies:
        for f in b.faces:
            p, n = _normal(f)
            if abs(n.z) > 1e-3: continue
            if r_in < math.hypot(p.x, p.y) / MM < r_out: out.append(f)
    return out


def offset(comp, faces, dist_mm, name):
    """Offset faces; for hole faces a NEGATIVE distance moves them into the material, i.e. enlarges the hole."""
    fs = comp.features.offsetFacesFeatures
    ft = fs.add(fs.createInput(list(faces), adsk.core.ValueInput.createByString('%g mm' % dist_mm)))
    ft.name = name
    return ft


# ---------------------------------------------------------------- deletions
def delete_sketch_feature(design, comp, sketch_name):
    """Delete a sketch and the extrude built from it (always the next timeline item in these parts), then any construction plane
    that no sketch uses any more."""
    sk = comp.sketches.itemByName(sketch_name)
    if sk is None: return 'no sketch ' + sketch_name
    tl = design.timeline; i = sk.timelineObject.index
    ext = adsk.fusion.ExtrudeFeature.cast(tl.item(i + 1).entity) if i + 1 < tl.count else None
    if ext is None: raise RuntimeError('no extrude after ' + sketch_name)
    ext.deleteMe(); sk.deleteMe()
    return 'deleted %s + its extrude' % sketch_name


def delete_unused_planes(comp):
    used = set()
    for s in comp.sketches:
        pl = adsk.fusion.ConstructionPlane.cast(s.referencePlane)
        if pl: used.add(pl.entityToken)
    n = 0
    for pl in [comp.constructionPlanes.item(i) for i in range(comp.constructionPlanes.count)]:
        if pl.entityToken not in used:
            try: pl.deleteMe(); n += 1
            except Exception: pass
    return n


# ---------------------------------------------------------------- ribs under the TPU pad (P21, part frame = assembly frame)
RIB_X = (28.0, 48.0, 80.0)          # transverse ribs: clear of the cam (x < 13), the L298N heat sink (x 52-72) and the ring screws (x 14.6 / 75.4)
RIB_T = 2.4
LEFT = (-9.8, 43.1)                 # middle plate at y -13.4..-10.3, left plate inner face y 43.6
RIGHT = (-43.1, -13.9)              # right plate inner face y -43.6
LONG_Y = (-2.0, 12.0)               # longitudinal ribs between x 48 and 80, either side of the heat sink (y 1-9)
LONG_T = 2.0
Z_DECK = 50.0                       # underside of the 2 mm deck


def _plane(comp, base, offset_mm, want_axis, want_value):
    pi = comp.constructionPlanes.createInput(); pi.setByOffset(base, adsk.core.ValueInput.createByReal(offset_mm * MM))
    pl = comp.constructionPlanes.add(pi)
    o = pl.geometry.origin; got = (o.x, o.y, o.z)[want_axis] / MM
    if abs(got - want_value) > 1e-6:                     # the base plane's normal points the other way: mirror the offset
        pl.deleteMe(); pi = comp.constructionPlanes.createInput(); pi.setByOffset(base, adsk.core.ValueInput.createByReal(-offset_mm * MM))
        pl = comp.constructionPlanes.add(pi)
    pl.isLightBulbOn = False
    return pl


def _poly_extrude(comp, plane, pts3, thick_mm, name, body):
    sk = comp.sketches.add(plane); sk.name = name
    L = sk.sketchCurves.sketchLines; sp = [sk.modelToSketchSpace(adsk.core.Point3D.create(*(c * MM for c in p))) for p in pts3]
    first = prev = None
    for i in range(len(sp)):
        if i == 0: prev = first = L.addByTwoPoints(sp[0], sp[1])
        elif i < len(sp) - 1: prev = L.addByTwoPoints(prev.endSketchPoint, sp[i + 1])
        else: L.addByTwoPoints(prev.endSketchPoint, first.startSketchPoint)
    ef = comp.features.extrudeFeatures
    inp = ef.createInput(sk.profiles.item(0), adsk.fusion.FeatureOperations.JoinFeatureOperation)
    inp.setSymmetricExtent(adsk.core.ValueInput.createByString('%g mm' % thick_mm), True)
    inp.participantBodies = [body]
    ft = ef.add(inp); ft.name = name
    return ft


def add_pad_ribs(design, comp):
    body = comp.bRepBodies.item(0); names = []
    for x in RIB_X:
        pl = _plane(comp, comp.yZConstructionPlane, x, 0, x); pl.name = 'Rev F rib plane x%g' % x
        y0, y1 = LEFT       # fish belly: 14 deep over the middle, 6 deep at the supports
        _poly_extrude(comp, pl, [(x, y0, Z_DECK), (x, y1, Z_DECK), (x, y1, Z_DECK - 6), (x, y1 - 12, Z_DECK - 14), (x, y0 + 12, Z_DECK - 14), (x, y0, Z_DECK - 6)],
                      RIB_T, 'Rev F rib x%g left' % x, body)
        y0, y1 = RIGHT      # shorter span: 8 deep over the middle, 5 at the supports
        _poly_extrude(comp, pl, [(x, y0, Z_DECK), (x, y1, Z_DECK), (x, y1, Z_DECK - 5), (x, y1 - 7, Z_DECK - 8), (x, y0 + 7, Z_DECK - 8), (x, y0, Z_DECK - 5)],
                      RIB_T, 'Rev F rib x%g right' % x, body)
        names.append(x)
    xa, xb = RIB_X[1] + RIB_T / 2, RIB_X[2] - RIB_T / 2
    for y in LONG_Y:
        pl = _plane(comp, comp.xZConstructionPlane, y, 1, y); pl.name = 'Rev F rib plane y%g' % y
        _poly_extrude(comp, pl, [(xa, y, Z_DECK), (xb, y, Z_DECK), (xb, y, Z_DECK - 12), (xa, y, Z_DECK - 12)], LONG_T, 'Rev F rib y%g' % y, body)
    return {'transverse_ribs_x': names, 'longitudinal_ribs_y': list(LONG_Y)}


# ---------------------------------------------------------------- the edit list
def _clear(label, finder, dist_mm, expect):
    def fn(design, comp):
        faces = finder(comp)
        if not faces or (expect is not None and len(faces) != expect): raise RuntimeError('%s: found %d faces, expected %s' % (label, len(faces), expect))
        offset(comp, faces, dist_mm, 'Rev F FDM clearance: ' + label)
        return {label: len(faces)}
    return fn


def _chain(*fns):
    def fn(design, comp):
        rep = {}
        for f in fns: rep.update(f(design, comp) or {})
        return rep
    return fn


EDITS = {
    'P08': (_clear('hex bore 11.25 -> 11.5 AF', lambda c: inner_hex(c, 11.25), -0.125, 6), 'sleeve hex bore 11.5 AF'),
    'P09': (_clear('hex bore 6.5 -> 6.6 AF', lambda c: inner_hex(c, 6.5), -0.05, 6), 'hex bore 6.6 AF'),
    'P10': (_clear('hex bore 6.5 -> 6.6 AF', lambda c: inner_hex(c, 6.5), -0.05, 6), 'hex bore 6.6 AF'),
    'P11': (_clear('hex bore 6.5 -> 6.6 AF', lambda c: inner_hex(c, 6.5), -0.05, 6), 'hex bore 6.6 AF'),
    'P03': (_clear('bore 7.5 -> 7.8', lambda c: inner_cyl(c, 3.75), -0.15, 1), 'bore 7.8'),
    'P04': (_clear('bore 7.5 -> 7.8', lambda c: inner_cyl(c, 3.75), -0.15, 1), 'bore 7.8'),
    'P05': (_clear('bore 7.5 -> 7.8', lambda c: inner_cyl(c, 3.75), -0.15, 1), 'bore 7.8'),
    'P06': (_clear('bore 7.5 -> 7.8', lambda c: inner_cyl(c, 3.75), -0.15, 1), 'bore 7.8'),
    'P07': (_clear('bore 3.2 -> 3.4', lambda c: inner_cyl(c, 1.6), -0.1, 1), 'idler bore 3.4'),
    'P13': (_chain(_clear('rail bore 3.2 -> 3.4', lambda c: inner_cyl(c, 1.6), -0.1, 1), _clear('pin bore 2.9 -> 3.0', lambda c: inner_cyl(c, 1.45), -0.05, 1)), 'rail bore 3.4, pin bore 3.0'),
    'P14': (_chain(_clear('rail bore 3.2 -> 3.4', lambda c: inner_cyl(c, 1.6), -0.1, 1), _clear('pin bore 2.9 -> 3.0', lambda c: inner_cyl(c, 1.45), -0.05, 1)), 'rail bore 3.4, pin bore 3.0'),
    'P02': (_clear('pin bore 2.9 -> 3.0', lambda c: inner_cyl(c, 1.45), -0.05, 1), 'pin bore 3.0'),
    'P01': (_chain(lambda d, c: {'boss': delete_sketch_feature(d, c, 'motor-side boss'), 'planes_removed': delete_unused_planes(c)},
                   _clear('pin bore 2.9 -> 3.0', lambda c: inner_cyl(c, 1.45), -0.05, 1)), '0.4 mm motor-side boss removed (47T face prints on the bed), pin bore 3.0'),
    'P16': (_clear('cluster pivot hole 3.1 -> 3.3', lambda c: inner_cyl(c, 1.55, at=(32.6, 0.0)), -0.1, 1), 'cluster pivot hole 3.3'),
    'P17': (_clear('cluster pivot hole 3.1 -> 3.3', lambda c: inner_cyl(c, 1.55, at=(32.6, 0.0)), -0.1, 1), 'cluster pivot hole 3.3'),
    'P12': (_clear('cam slots 3.3 -> 3.5 wide', slot_walls, -0.1, None), 'cam slots 3.5 wide'),
    'M01': (lambda d, c: {'tap': delete_sketch_feature(d, c, 'M2 tap drill'), 'planes_removed': delete_unused_planes(c)}, 'no M2 tap drills - wheels are pressed on'),
    'P21': (add_pad_ribs, 'ribs under the TPU pad (3 transverse, 2 longitudinal)'),
}


def dry_run(only=None):
    """Open the parts in EDITS (or `only`) invisibly and report what each finder would select. Changes nothing."""
    app = G.app(); prev = app.activeDocument; rep = {}
    finders = {'P08': [lambda c: inner_hex(c, 11.25)], 'P09': [lambda c: inner_hex(c, 6.5)], 'P10': [lambda c: inner_hex(c, 6.5)], 'P11': [lambda c: inner_hex(c, 6.5)],
               'P03': [lambda c: inner_cyl(c, 3.75)], 'P04': [lambda c: inner_cyl(c, 3.75)], 'P05': [lambda c: inner_cyl(c, 3.75)], 'P06': [lambda c: inner_cyl(c, 3.75)],
               'P07': [lambda c: inner_cyl(c, 1.6)], 'P13': [lambda c: inner_cyl(c, 1.6), lambda c: inner_cyl(c, 1.45)], 'P14': [lambda c: inner_cyl(c, 1.6), lambda c: inner_cyl(c, 1.45)],
               'P01': [lambda c: inner_cyl(c, 1.45)], 'P02': [lambda c: inner_cyl(c, 1.45)],
               'P16': [lambda c: inner_cyl(c, 1.55, at=(32.6, 0.0)), lambda c: inner_cyl(c, 1.55)], 'P17': [lambda c: inner_cyl(c, 1.55, at=(32.6, 0.0)), lambda c: inner_cyl(c, 1.55)],
               'P12': [slot_walls]}
    for pre in (only or list(finders) + ['M01', 'P21']):
        f = part_file(pre); d = app.documents.open(f, False)
        try:
            ds = adsk.fusion.Design.cast(d.products.itemByProductType('DesignProductType')); c = ds.rootComponent
            row = {'counts': [len(fn(c)) for fn in finders.get(pre, [])], 'in_use_by': [u.displayName for u in f.inUseBy], 'v': f.versionNumber}
            if pre in ('M01', 'P01'):
                row['sketches'] = [s.name for s in c.sketches]; row['planes'] = c.constructionPlanes.count
            if pre == 'P21':
                row['bodies'] = c.bRepBodies.count; row['yz_normal'] = [round(v, 3) for v in c.yZConstructionPlane.geometry.normal.asArray()]; row['xz_normal'] = [round(v, 3) for v in c.xZConstructionPlane.geometry.normal.asArray()]
            rep[pre] = row
        finally:
            d.close(False)
    try: prev.activate()
    except Exception: pass
    return rep


def edit_part(prefix, save=True):
    """Open the part document, apply its edit, check the timeline, save with a description, close.
    Nothing is saved if an edit raises or any timeline item turns unhealthy."""
    fn, what = EDITS[prefix]
    app = G.app(); prev = app.activeDocument; f = part_file(prefix)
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
            doc.save('Rev F: ' + what); rep['saved'] = True
    finally:
        doc.close(False)
        try: prev.activate()
        except Exception: pass
    return rep


def apply(prefixes, save=True):
    out = {}
    for p in prefixes:
        try: out[p] = edit_part(p, save)
        except Exception as e: out[p] = {'error': str(e)[:300]}
    return out

"""G17Gear - involute spur gear with profile shift for Fusion (no add-in needed, run from Utilities > Scripts and Add-Ins).

Asks for:  teeth, module, profile shift x, face width, bore diameter, root fillet radius, backlash thinning
and creates a new component in the active design. Tooth 0 is centred on +X, the gear axis is +Z, all lengths in mm.

Geometry: pressure angle 20 deg, addendum m(1+x), dedendum m(1.25-x), tooth thickness on the pitch circle
m(pi/2 + 2x tan20) - thinning. Each flank is a fitted spline through points of the exact involute
(half-angle psi(rho) = s/2r + inv(alpha) - inv(acos(rb/rho))); below the base circle the flank is radial.
"""
import adsk.core, adsk.fusion, math, traceback

MM = 0.1                                   # Fusion's internal length unit is cm


def inv(a): return math.tan(a) - a


def gear_numbers(z, m, x, alpha_deg=20.0):
    al = math.radians(alpha_deg); r = m * z / 2.0
    return dict(r=r, rb=r * math.cos(al), ra=r + m * (1.0 + x), rf=r - m * (1.25 - x), al=al)


def draw_outline(sketch, z, m, x, thin=0.05, nfit=8):
    g = gear_numbers(z, m, x); r, rb, ra, rf, al = g['r'], g['rb'], g['ra'], g['rf'], g['al']
    s = m * (math.pi / 2.0 + 2.0 * x * math.tan(al)) - thin

    def psi(rho):
        if rho <= rb: return s / (2 * r) + inv(al)
        return s / (2 * r) + inv(al) - inv(math.acos(rb / rho))

    if psi(ra) <= 0: raise ValueError('tooth is pointed: reduce the profile shift')
    rs = max(rf, rb * 1.0005)
    # radial run-out below the base circle only when it is a real segment (> 0.1 m); two points a few microns apart make the spline wiggle
    radii = ([rf] if rf < rb - 0.1 * m else []) + [rs + (ra - rs) * (i / (nfit - 1.0)) ** 1.3 for i in range(nfit)]
    tau = 2 * math.pi / z
    P = lambda rho, a: adsk.core.Point3D.create(rho * math.cos(a) * MM, rho * math.sin(a) * MM, 0)
    splines = sketch.sketchCurves.sketchFittedSplines; arcs = sketch.sketchCurves.sketchArcs
    sketch.isComputeDeferred = True
    right, left = [], []
    for i in range(z):
        for sign, store in ((-1, right), (+1, left)):
            pts = adsk.core.ObjectCollection.create()
            for rho in radii: pts.add(P(rho, i * tau + sign * psi(rho)))
            store.append(splines.add(pts))
    for i in range(z):
        th = i * tau; j = (i + 1) % z
        arcs.addByThreePoints(right[i].endSketchPoint, P(ra, th), left[i].endSketchPoint)                       # tooth tip
        arcs.addByThreePoints(left[i].startSketchPoint, P(radii[0], th + tau / 2.0), right[j].startSketchPoint)   # root
    sketch.isComputeDeferred = False
    g['r_root_edge'] = radii[0]
    return g


def build_gear(design, z, m=1.0, x=0.0, width=6.0, bore=0.0, fillet=0.3, thin=0.05, name=None):
    root = design.rootComponent
    occ = root.occurrences.addNewComponent(adsk.core.Matrix3D.create()); comp = occ.component
    comp.name = name or ('Gear %dT m%g x%+g' % (z, m, x))
    sk = comp.sketches.add(comp.xYConstructionPlane); sk.name = 'involute outline'
    g = draw_outline(sk, z, m, x, thin)
    prof = max([sk.profiles.item(i) for i in range(sk.profiles.count)],
               key=lambda p: p.areaProperties(adsk.fusion.CalculationAccuracy.LowCalculationAccuracy).area)
    ext = comp.features.extrudeFeatures
    body = ext.addSimple(prof, adsk.core.ValueInput.createByReal(width * MM), adsk.fusion.FeatureOperations.NewBodyFeatureOperation).bodies.item(0)
    body.name = comp.name
    note = ''
    if fillet > 0:
        try:
            edges = adsk.core.ObjectCollection.create()
            for e in body.edges:
                a, b = e.startVertex.geometry, e.endVertex.geometry
                if abs(a.z - b.z) < 1e-6: continue                                   # keep only edges that run along the axis
                if abs(math.hypot(a.x, a.y) / MM - g['r_root_edge']) < 1e-3: edges.add(e)
            fi = comp.features.filletFeatures.createInput()
            fi.addConstantRadiusEdgeSet(edges, adsk.core.ValueInput.createByReal(fillet * MM), False)
            comp.features.filletFeatures.add(fi)
            note = 'root fillet %.2f on %d edges' % (fillet, edges.count)
        except Exception as ex:
            note = 'root fillet skipped (%s)' % str(ex)[:60]
    if bore > 0:
        s2 = comp.sketches.add(comp.xYConstructionPlane); s2.name = 'bore'
        s2.sketchCurves.sketchCircles.addByCenterRadius(adsk.core.Point3D.create(0, 0, 0), bore / 2.0 * MM)
        ci = ext.createInput(s2.profiles.item(0), adsk.fusion.FeatureOperations.CutFeatureOperation)
        ci.setDistanceExtent(False, adsk.core.ValueInput.createByReal(width * MM)); ci.participantBodies = [body]
        ext.add(ci)
    g.update(name=comp.name, note=note, volume_cm3=body.volume)
    return g


def run(context):
    ui = None
    try:
        app = adsk.core.Application.get(); ui = app.userInterface
        design = adsk.fusion.Design.cast(app.activeProduct)
        if not design:
            ui.messageBox('Open a design first.'); return
        text, cancelled = ui.inputBox('teeth, module, profile shift x, face width, bore dia, root fillet, backlash thinning  (mm)',
                                      'G17 involute gear', '13, 1, 0.3, 5, 3, 0.3, 0.05')
        if cancelled: return
        v = [float(t) for t in text.replace(';', ',').split(',')]
        v += [1.0, 0.0, 6.0, 0.0, 0.3, 0.05][len(v) - 1:] if len(v) < 7 else []
        z, m, x, width, bore, fillet, thin = int(round(v[0])), v[1], v[2], v[3], v[4], v[5], v[6]
        if z < 8 or m <= 0 or width <= 0: raise ValueError('need teeth >= 8, module > 0, width > 0')
        g = build_gear(design, z, m, x, width, bore, fillet, thin)
        ui.messageBox('%s\npitch dia %.3f   base dia %.3f\ntip dia %.3f   root dia %.3f\n%s\n\n'
                      'Pair check: shifts that add up to zero keep the centre distance m(z1+z2)/2; add about 0.1 mm for printed gears.\n'
                      'No undercut when teeth >= 17(1 - x).' % (g['name'], 2 * g['r'], 2 * g['rb'], 2 * g['ra'], 2 * g['rf'], g['note']))
    except Exception:
        if ui: ui.messageBox('G17Gear failed:\n' + traceback.format_exc())

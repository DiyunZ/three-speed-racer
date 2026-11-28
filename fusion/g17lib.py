"""G17 racer - Fusion modelling helpers. All public dimensions in mm (Fusion API works in cm internally).
Assembly frame: X forward, Y to the car's LEFT, Z up, origin on the rear-axle axis at the car centre plane.
'ycar' is the design's lateral coordinate measured from the inner face of the LEFT side plate toward the right (0..W)."""
import adsk.core, adsk.fusion, math, json, traceback

MM = 0.1
W = 87.3
C = 32.6
R_TIRE = 33.6
NEW, JOIN, CUT, INTERSECT = (adsk.fusion.FeatureOperations.NewBodyFeatureOperation, adsk.fusion.FeatureOperations.JoinFeatureOperation,
                             adsk.fusion.FeatureOperations.CutFeatureOperation, adsk.fusion.FeatureOperations.IntersectFeatureOperation)
OPS = {'new': NEW, 'join': JOIN, 'cut': CUT, 'intersect': INTERSECT}

def app(): return adsk.core.Application.get()
def des(): return adsk.fusion.Design.cast(app().activeProduct)
def root(): return des().rootComponent
def vr(mm): return adsk.core.ValueInput.createByReal(mm * MM)
def pt(x, y, z=0.0): return adsk.core.Point3D.create(x * MM, y * MM, z * MM)
def yf(ycar): return W / 2.0 - ycar

def matrix(origin, xa, ya, za):
    m = adsk.core.Matrix3D.create()
    m.setWithCoordinateSystem(pt(*origin), adsk.core.Vector3D.create(*xa), adsk.core.Vector3D.create(*ya), adsk.core.Vector3D.create(*za))
    return m

def T_identity(): return adsk.core.Matrix3D.create()

def T_profile(ycar, x=0.0, z=0.0, phase=0.0):
    """Local x,y = car X,Z (rotated by 'phase' about the lateral axis); local z = toward the car's RIGHT (+ycar). Local origin at (x, ycar, z)."""
    c, s = math.cos(phase), math.sin(phase)
    return matrix((x, yf(ycar), z), (c, 0, s), (-s, 0, c), (0, -1, 0))

def T_profile_flipped(ycar, x=0.0, z=0.0):
    """Same as T_profile but local z points to the car's LEFT (-ycar)."""
    return matrix((x, yf(ycar), z), (1, 0, 0), (0, 0, -1), (0, 1, 0))

def T_yaw(x, ycar, z, deg=0.0):
    a = math.radians(deg); c, s = math.cos(a), math.sin(a)
    return matrix((x, yf(ycar), z), (c, s, 0), (-s, c, 0), (0, 0, 1))

def find_occ(name, parent=None):
    parent = parent or root()
    for o in parent.occurrences:
        if o.component.name == name: return o
    return None

def delete_occ(name):
    """Delete every occurrence of the named component, copies first: deleting the original occurrence first leaves a ghost
    component behind that keeps the name reserved, and the replacement then gets a ' (1)' suffix."""
    occs = [o for o in root().occurrences if o.component.name == name]
    for o in reversed(occs): o.deleteMe()
    return len(occs)

class Part:
    def __init__(self, name, transform=None, replace=True, material=None, color=None):
        if replace: delete_occ(name)
        self.occ = root().occurrences.addNewComponent(transform or T_identity())
        self.comp = self.occ.component
        self.comp.name = name
        self._planes = {}
        self.body = None
    @classmethod
    def wrap(cls, comp):
        """Part helper around an existing component (e.g. the root component of a part document) instead of a new occurrence."""
        p = cls.__new__(cls); p.occ = None; p.comp = comp; p._planes = {}; p.body = None
        return p
    # ---- sketching ----
    def plane(self, z):
        if abs(z) < 1e-9: return self.comp.xYConstructionPlane
        key = round(z, 4)
        if key not in self._planes:
            pi = self.comp.constructionPlanes.createInput()
            pi.setByOffset(self.comp.xYConstructionPlane, vr(z))
            pl = self.comp.constructionPlanes.add(pi); pl.isLightBulbOn = False
            self._planes[key] = pl
        return self._planes[key]
    def sketch(self, z=0.0, name=None):
        sk = self.comp.sketches.add(self.plane(z))
        if name: sk.name = name
        sk.isComputeDeferred = True
        return sk
    @staticmethod
    def circle(sk, x, y, r): return sk.sketchCurves.sketchCircles.addByCenterRadius(pt(x, y), r * MM)
    @staticmethod
    def rect(sk, x0, y0, x1, y1): return sk.sketchCurves.sketchLines.addTwoPointRectangle(pt(x0, y0), pt(x1, y1))
    @staticmethod
    def poly(sk, pts):
        L = sk.sketchCurves.sketchLines; first = prev = None
        for i in range(len(pts)):
            a = pts[i]; b = pts[(i + 1) % len(pts)]
            if i == 0:
                ln = L.addByTwoPoints(pt(*a), pt(*b)); first = ln
            elif i == len(pts) - 1:
                ln = L.addByTwoPoints(prev.endSketchPoint, first.startSketchPoint)
            else:
                ln = L.addByTwoPoints(prev.endSketchPoint, pt(*b))
            prev = ln
    @staticmethod
    def rrect(sk, x0, y0, x1, y1, r):
        L = sk.sketchCurves.sketchLines; A = sk.sketchCurves.sketchArcs
        x0, x1 = min(x0, x1), max(x0, x1); y0, y1 = min(y0, y1), max(y0, y1)
        r = min(r, (x1 - x0) / 2 - 1e-3, (y1 - y0) / 2 - 1e-3)
        L.addByTwoPoints(pt(x0 + r, y0), pt(x1 - r, y0)); L.addByTwoPoints(pt(x1, y0 + r), pt(x1, y1 - r))
        L.addByTwoPoints(pt(x1 - r, y1), pt(x0 + r, y1)); L.addByTwoPoints(pt(x0, y1 - r), pt(x0, y0 + r))
        for cx, cy, a0 in ((x1 - r, y0 + r, -90), (x1 - r, y1 - r, 0), (x0 + r, y1 - r, 90), (x0 + r, y0 + r, 180)):
            sp = pt(cx + r * math.cos(math.radians(a0)), cy + r * math.sin(math.radians(a0)))
            A.addByCenterStartSweep(pt(cx, cy), sp, math.pi / 2)
    @staticmethod
    def sector(sk, r0, r1, a0, a1, cx=0.0, cy=0.0):
        """Annular sector between radii r0<r1 and angles a0<a1 (rad)."""
        L = sk.sketchCurves.sketchLines; A = sk.sketchCurves.sketchArcs
        P = lambda r, a: pt(cx + r * math.cos(a), cy + r * math.sin(a))
        A.addByCenterStartSweep(pt(cx, cy), P(r1, a0), a1 - a0); A.addByCenterStartSweep(pt(cx, cy), P(r0, a0), a1 - a0)
        L.addByTwoPoints(P(r0, a0), P(r1, a0)); L.addByTwoPoints(P(r0, a1), P(r1, a1))
    @staticmethod
    def hexagon(sk, af, cx=0.0, cy=0.0, rot=0.0):
        r = af / math.sqrt(3.0)
        Part.poly(sk, [(cx + r * math.cos(rot + i * math.pi / 3), cy + r * math.sin(rot + i * math.pi / 3)) for i in range(6)])
    @staticmethod
    def double_d(sk, d, flat, cx=0.0, cy=0.0, rot90=False):
        """Circle of diameter d with two flats 'flat' apart. Flats are parallel to local x (normal = local y); rot90 turns them parallel to local y."""
        r = d / 2.0; h = flat / 2.0; xf = math.sqrt(r * r - h * h)
        L = sk.sketchCurves.sketchLines; A = sk.sketchCurves.sketchArcs
        q = (lambda x, y: pt(cx - y, cy + x)) if rot90 else (lambda x, y: pt(cx + x, cy + y))
        L.addByTwoPoints(q(-xf, h), q(xf, h)); L.addByTwoPoints(q(-xf, -h), q(xf, -h))
        a = math.atan2(h, xf)
        A.addByCenterStartSweep(pt(cx, cy), q(xf, -h), 2 * a); A.addByCenterStartSweep(pt(cx, cy), q(-xf, h), 2 * a)
    # ---- features ----
    def _profiles(self, sk, which):
        sk.isComputeDeferred = False
        profs = [sk.profiles.item(i) for i in range(sk.profiles.count)]
        if not profs: raise RuntimeError('no profiles in sketch ' + sk.name)
        if which == 'all': sel = profs
        else:
            areas = [(p.areaProperties(adsk.fusion.CalculationAccuracy.LowCalculationAccuracy).area, p) for p in profs]
            areas.sort(key=lambda t: t[0])
            if which == 'largest': sel = [areas[-1][1]]
            elif which == 'smallest': sel = [areas[0][1]]
            elif which == 'all_but_largest': sel = [a[1] for a in areas[:-1]]
            elif which == 'ring':
                rings = [a for a in areas if a[1].profileLoops.count > 1]
                if not rings: raise RuntimeError('no ring profile in ' + sk.name)
                sel = [rings[-1][1]]
            else: raise ValueError(which)
        oc = adsk.core.ObjectCollection.create()
        for p in sel: oc.add(p)
        return oc
    def extrude(self, sk, dist, op='new', which='largest', body=None):
        """Extrude profiles of sketch 'sk' by signed distance 'dist' (mm) from the sketch plane."""
        ef = self.comp.features.extrudeFeatures
        inp = ef.createInput(self._profiles(sk, which), OPS[op])
        inp.setDistanceExtent(False, vr(dist))
        if op != 'new':
            tgt = body or self.body
            if tgt: inp.participantBodies = [tgt]
        f = ef.add(inp)
        if op == 'new' and self.body is None: self.body = f.bodies.item(0)
        return f
    def cyl(self, p1, p2, r, op='join'):
        """Cylinder between two local points (mm) via a base feature, joined to / cut from the main body."""
        tmp = adsk.fusion.TemporaryBRepManager.get()
        b = tmp.createCylinderOrCone(pt(*p1), r * MM, pt(*p2), r * MM)
        return self._base(b, op)
    def cone(self, p1, r1, p2, r2, op='join'):
        """Cone frustum between two local points (mm)."""
        tmp = adsk.fusion.TemporaryBRepManager.get()
        return self._base(tmp.createCylinderOrCone(pt(*p1), r1 * MM, pt(*p2), r2 * MM), op)
    def box(self, x0, y0, z0, x1, y1, z1, op='join'):
        tmp = adsk.fusion.TemporaryBRepManager.get()
        cx, cy, cz = (x0 + x1) / 2, (y0 + y1) / 2, (z0 + z1) / 2
        obb = adsk.core.OrientedBoundingBox3D.create(pt(cx, cy, cz), adsk.core.Vector3D.create(1, 0, 0), adsk.core.Vector3D.create(0, 1, 0),
                                                     abs(x1 - x0) * MM, abs(y1 - y0) * MM, abs(z1 - z0) * MM)
        return self._base(tmp.createBox(obb), op)
    def _base(self, tempBody, op):
        bf = self.comp.features.baseFeatures.add(); bf.startEdit()
        nb = self.comp.bRepBodies.add(tempBody, bf); bf.finishEdit()
        nb = bf.bodies.item(0)
        if op == 'new' or self.body is None:
            if self.body is None: self.body = nb
            return nb
        tools = adsk.core.ObjectCollection.create(); tools.add(nb)
        ci = self.comp.features.combineFeatures.createInput(self.body, tools)
        ci.operation = OPS[op]; ci.isKeepToolBodies = False
        self.comp.features.combineFeatures.add(ci)
        return self.body
    def finish(self, body_name=None, appearance=None, material=None):
        if self.body is not None and body_name: self.body.name = body_name
        if appearance is not None:
            for b in self.comp.bRepBodies: b.appearance = appearance
        if material is not None:
            for b in self.comp.bRepBodies: b.material = material
        return self

# ---------------- involute gear outline ----------------
def inv(a): return math.tan(a) - a

def gear_outline(sk, z, m=1.0, x=0.0, alpha_deg=20.0, thin=0.05, nfit=6):
    """Draw a full involute spur-gear outline centred on the sketch origin. Tooth 0 is centred on +X."""
    al = math.radians(alpha_deg); r = m * z / 2.0; rb = r * math.cos(al)
    ra = r + m * (1.0 + x); rf = r - m * (1.25 - x)
    s = m * (math.pi / 2.0 + 2.0 * x * math.tan(al)) - thin
    def psi(rho):
        if rho <= rb: return s / (2 * r) + inv(al)
        return s / (2 * r) + inv(al) - inv(math.acos(rb / rho))
    rs = max(rf, rb * 1.0005)
    # radial run-out below the base circle only when it is long enough to be a real segment: two spline points a few microns apart
    # (41T: rb - rf = 0.014) make the fitted spline wiggle and leave a 3 um sliver face at every root corner
    radii = [rf] if rf < rb - 0.1 * m else []
    radii += [rs + (ra - rs) * (i / (nfit - 1.0)) ** 1.3 for i in range(nfit)]
    tau = 2 * math.pi / z
    SPL = sk.sketchCurves.sketchFittedSplines; ARC = sk.sketchCurves.sketchArcs
    right, left = [], []
    for i in range(z):
        th = i * tau
        for sign, store in ((-1, right), (+1, left)):
            oc = adsk.core.ObjectCollection.create()
            for rho in radii:
                a = th + sign * psi(rho); oc.add(pt(rho * math.cos(a), rho * math.sin(a)))
            store.append(SPL.add(oc))
    pa, pf = psi(ra), psi(radii[0])
    for i in range(z):
        th = i * tau
        ARC.addByThreePoints(right[i].endSketchPoint, pt(ra * math.cos(th), ra * math.sin(th)), left[i].endSketchPoint)
        j = (i + 1) % z; mid = th + tau / 2.0
        ARC.addByThreePoints(left[i].startSketchPoint, pt(radii[0] * math.cos(mid), radii[0] * math.sin(mid)), right[j].startSketchPoint)
    return dict(r=r, rb=rb, ra=ra, rf=rf)

def log_result(fn):
    """Run fn() and print a JSON result with traceback on error (MCP scripts capture stdout)."""
    out = {}
    try:
        out['result'] = fn(); out['ok'] = True
    except Exception:
        out['ok'] = False; out['error'] = traceback.format_exc()[-1800:]
    print(json.dumps(out, default=str))

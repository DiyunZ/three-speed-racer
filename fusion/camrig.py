"""Scratch test rig for the shift cam: builds ONE cam variant + two follower pins in a new, unsaved Fusion document, drives the cam with
contact analysis on (the same way a mouse drag does) and reports where - if anywhere - the contact solver stalls. The document is closed
without saving. Nothing in the G17 project is touched.   import camrig; camrig.run_variant(dict(...))"""
import adsk.core, adsk.fusion, math, time, traceback
import g17lib as G
import g17build as B


def _law(b, beta, leave, arrive):
    def blend(u, b=b):
        if u <= 0: return 0.0
        if u >= 1: return 1.0
        vm = 1 / (1 - b)
        if u < b: return 0.5 * vm / b * u * u
        if u > 1 - b: return 1 - 0.5 * vm / b * (1 - u) ** 2
        return 0.5 * vm * b + vm * (u - b)
    B._blend = blend; B.CAM_B, B.CAM_BETA, B.CAM_LEAVE, B.CAM_ARRIVE = b, beta, leave, arrive


def _cyl(comp, p1, p2, r):
    tmp = adsk.fusion.TemporaryBRepManager.get()
    body = tmp.createCylinderOrCone(G.pt(*p1), r * G.MM, G.pt(*p2), r * G.MM)
    bf = comp.features.baseFeatures.add(); bf.startEdit(); comp.bRepBodies.add(body, bf); bf.finishEdit()


def run_variant(v):
    """v: law=(b, beta, leave, arrive), tail, slot=dict(kwargs for g17build._slot), step (deg per drive increment), single (also test each pin alone)"""
    app = G.app(); rep = {'variant': {k: v[k] for k in v}}; t0 = time.time(); doc = None
    saved = (B._blend, B.CAM_B, B.CAM_BETA, B.CAM_LEAVE, B.CAM_ARRIVE, B.CAM_TAIL)
    try:
        _law(*v['law']); B.CAM_TAIL = v.get('tail', 5.0)
        doc = app.documents.add(adsk.core.DocumentTypes.FusionDesignDocumentType)
        des = G.des(); root = G.root()
        base = root.occurrences.addNewComponent(G.T_identity()); base.component.name = 'rig base'
        _cyl(base.component, (40, -5, 0), (40, 5, 0), 2.0); base.isGroundToParent = True
        ox, oy, oz = v.get('origin', (0.0, 0.0, 0.0))
        p = G.Part('rig cam', G.T_yaw(ox, G.W / 2.0 - oy, oz, B.TH['2']))
        s = p.sketch(0, 'disc'); G.Part.circle(s, 0, 0, B.CAM_R); p.extrude(s, 4.0, 'new', 'all')
        for sl, phi in (('A', 180.0), ('B', 0.0)):
            s = p.sketch(0, 'slot ' + sl); B._slot(s, sl, phi, **v.get('slot', {})); p.extrude(s, 4.0, 'cut', 'all')
        s = p.sketch(0, 'bore'); G.Part.circle(s, 0, 0, 3.8); p.extrude(s, 4.0, 'cut', 'all')
        if v.get('recess'): B.recess_slot_ring(p.comp)
        if v.get('top_chamfer'): rep['chamfer_edges'] = B.chamfer_slot_tops(p.comp, v['top_chamfer'])
        cam = p.occ; rep['cam_faces'] = cam.bRepBodies.item(0).faces.count
        pins = []
        for nm, y in (('rig pin A', B.CAM_R0 + B.disp('A', B.TH['2'])), ('rig pin B', -(B.CAM_R0 + B.disp('B', B.TH['2'])))):
            o = root.occurrences.addNewComponent(G.T_identity()); o.component.name = nm
            z0, z1 = v.get('pin_z', (-5.0, 9.0))
            _cyl(o.component, (ox, oy + y, oz + z0), (ox, oy + y, oz + z1), 1.5); pins.append(o)
        des.computeAll()
        KP = adsk.fusion.JointKeyPointTypes.MiddleKeyPoint; ZD = adsk.fusion.JointDirections.ZAxisJointDirection
        def joint(name, occ, face, kind):
            geo = adsk.fusion.JointGeometry.createByNonPlanarFace(face, KP)
            inp = root.asBuiltJoints.createInput(occ, base, geo)
            if kind == 'rev': inp.setAsRevoluteJointMotion(ZD)
            else: inp.setAsSliderJointMotion(ZD)
            j = root.asBuiltJoints.add(inp); j.name = name; return j.jointMotion
        rod = B._cyl_face(base, 2.0, (0, 1, 0))
        jc = joint('cam', cam, B._cyl_face(cam, 3.8, (0, 0, 1)), 'rev')
        jp = [joint('pin A', pins[0], rod, 'sl'), joint('pin B', pins[1], rod, 'sl')]
        if v.get('forks'):                      # a dummy fork behind each pin, tied to it by a 1:1 motion link as in the assembly
            for i, tag in enumerate('AB'):
                o = root.occurrences.addNewComponent(G.T_identity()); o.component.name = 'rig fork ' + tag
                _cyl(o.component, (ox + 60, oy + (20 if i == 0 else -20), oz), (ox + 60, oy + (20 if i == 0 else -20), oz + 5), 3.0)
                des.computeAll()
                inp = root.asBuiltJoints.createInput(o, base, adsk.fusion.JointGeometry.createByNonPlanarFace(B._cyl_face(base, 2.0, (0, 1, 0)), KP)); inp.setAsSliderJointMotion(ZD)
                jf = root.asBuiltJoints.add(inp)
                jf.name = 'fork ' + tag
                if v['forks'] == 'locked slider':            # instead of a motion link: a second slider fork-pin whose travel limits are 0..0
                    inp2 = root.asBuiltJoints.createInput(o, pins[i], adsk.fusion.JointGeometry.createByNonPlanarFace(B._cyl_face(base, 2.0, (0, 1, 0)), KP)); inp2.setAsSliderJointMotion(ZD)
                    j2 = root.asBuiltJoints.add(inp2); j2.name = 'fork-pin ' + tag
                    lm = j2.jointMotion.slideLimits; lm.isMinimumValueEnabled = True; lm.minimumValue = 0.0; lm.isMaximumValueEnabled = True; lm.maximumValue = 0.0
                else:
                    li = root.motionLinks.createInput(root.asBuiltJoints.itemByName('pin ' + tag), jf)
                    li.valueOne = adsk.core.ValueInput.createByString('10 mm'); li.valueTwo = adsk.core.ValueInput.createByString('10 mm'); li.isReversed = bool(v.get('reversed'))
                    root.motionLinks.add(li)
        rings = []
        if v.get('ring_forks'):                 # forks that are pushed by the pins through a second contact (pin in a bore), no motion link at all
            tmpm = adsk.fusion.TemporaryBRepManager.get(); gap = v['ring_forks']
            for i, tag in enumerate('AB'):
                y = oy + (B.CAM_R0 + B.disp('A', B.TH['2']) if i == 0 else -(B.CAM_R0 + B.disp('B', B.TH['2'])))
                o = root.occurrences.addNewComponent(G.T_identity()); o.component.name = 'rig ring fork ' + tag
                outer = tmpm.createCylinderOrCone(G.pt(ox, y, oz - 9), 3.5 * G.MM, G.pt(ox, y, oz - 2), 3.5 * G.MM)
                inner = tmpm.createCylinderOrCone(G.pt(ox, y, oz - 9.5), (1.5 + gap) * G.MM, G.pt(ox, y, oz - 1.5), (1.5 + gap) * G.MM)
                tmpm.booleanOperation(outer, inner, adsk.fusion.BooleanTypes.DifferenceBooleanType)
                bf = o.component.features.baseFeatures.add(); bf.startEdit(); o.component.bRepBodies.add(outer, bf); bf.finishEdit()
                des.computeAll()
                inp = root.asBuiltJoints.createInput(o, base, adsk.fusion.JointGeometry.createByNonPlanarFace(B._cyl_face(base, 2.0, (0, 1, 0)), KP)); inp.setAsSliderJointMotion(ZD)
                root.asBuiltJoints.add(inp).name = 'ring fork ' + tag; rings.append(o)
        sets = {'both': des.contactSets.add([cam, pins[0], pins[1]] + rings)}
        if v.get('single'):
            sets['A only'] = des.contactSets.add([cam, pins[0]]); sets['B only'] = des.contactSets.add([cam, pins[1]])
        step = v.get('step', 1.0)
        def home():
            des.isContactAnalysisEnabled = False
            jc.rotationValue = 0.0
            for j in jp: j.slideValue = 0.0
            for tag in 'AB':
                jr = root.asBuiltJoints.itemByName('ring fork ' + tag)
                if jr: jr.jointMotion.slideValue = 0.0
        def sweep(targets):
            des.isContactAnalysisEnabled = True; des.isContactSetAnalysis = True
            deg = 0.0; log = []
            for target in targets:
                sg = 1.0 if target > deg else -1.0
                while abs(target - deg) > 1e-6:
                    deg += sg * min(step, abs(target - deg)); jc.rotationValue = math.radians(deg); rb = math.degrees(jc.rotationValue)
                    if abs(rb - deg) > 0.3 * step + 0.05:
                        log.append('STALL at cam angle %.1f (pins %.3f / %.3f)' % (B.TH['2'] + rb, jp[0].slideValue * 10, jp[1].slideValue * 10)); return log
                extra = ''.join(' ring%s %.3f' % (t, root.asBuiltJoints.itemByName('ring fork ' + t).jointMotion.slideValue * 10) for t in 'AB') if rings else ''
                if v.get('forks'): extra += ''.join(' fork%s %.3f' % (t, root.asBuiltJoints.itemByName('fork ' + t).jointMotion.slideValue * 10) for t in 'AB')
                log.append('%.0f ok (%.3f / %.3f)%s' % (B.TH['2'] + deg, jp[0].slideValue * 10, jp[1].slideValue * 10, extra))
            return log
        for nm, cs in sets.items():
            for other in sets.values(): other.isSuppressed = other is not cs
            home(); rep[nm + ' up'] = sweep((50.0, 0.0)); home(); rep[nm + ' down'] = sweep((-50.0, -100.0, -50.0, 0.0, 50.0))
    except Exception:
        rep['error'] = traceback.format_exc()[-1500:]
    finally:
        B._blend, B.CAM_B, B.CAM_BETA, B.CAM_LEAVE, B.CAM_ARRIVE, B.CAM_TAIL = saved
        try:
            if doc: doc.close(False)
        except Exception: rep['close_error'] = traceback.format_exc()[-300:]
    rep['sec'] = round(time.time() - t0, 1)
    return rep

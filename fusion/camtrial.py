"""Try cam-slot variants in the REAL assembly: rebuild P12 (new version), pull it into the open assembly, drive the cam through the whole
travel with contact analysis on, report. The assembly itself is never saved here."""
import adsk.core, adsk.fusion, math, time, json
import g17lib as G
import g17build as B


def sweep_assembly(step=1.0, targets=(49.9, 0.0, -50.0, -99.9, -50.0, 0.0, 49.9, 0.0)):
    des = G.des(); root = G.root()
    J = lambda n_: root.asBuiltJoints.itemByName(n_).jointMotion
    jc, pA, pB, fA, fB = J('G17 Shift cam (servo)'), J('G17 Follower pin A slide'), J('G17 Follower pin B slide'), J('G17 Fork A on rail'), J('G17 Fork B on rail')
    locks = {k: root.motionLinks.itemByName(nm) for k, nm in B.LOCK_NAMES.items()}
    was = [k for k, l in locks.items() if not l.isSuppressed]
    for l in locks.values(): l.isSuppressed = True
    def home():
        des.isContactAnalysisEnabled = False
        jc.rotationValue = 0.0
        for j in (pA, pB, fA, fB): j.slideValue = 0.0
    home(); des.isContactAnalysisEnabled = True; des.isContactSetAnalysis = True
    deg = 0.0; log = []; ok = True
    for target in targets:
        s = 1.0 if target > deg else -1.0
        while abs(target - deg) > 1e-6:
            deg += s * min(step, abs(target - deg)); jc.rotationValue = math.radians(deg); rb = math.degrees(jc.rotationValue)
            if abs(rb - deg) > 0.3 * step + 0.05:
                log.append('STALL at %.1f (pins %.3f / %.3f)' % (115 + rb, pA.slideValue * 10, pB.slideValue * 10)); ok = False; break
        if not ok: break
        log.append('%.0f ok (%.3f / %.3f)' % (115 + deg, pA.slideValue * 10, pB.slideValue * 10))
    home()
    for k in was: locks[k].isSuppressed = False
    des.isContactAnalysisEnabled = True; des.isContactSetAnalysis = True
    return ok, log


def trial(slot_kw, chamfer, note, recess=False):
    r = B.rebuild_cam_slots(save=True, slot_kw=slot_kw, chamfer=chamfer, recess=recess, note=' | trial: ' + note)
    if not r.get('saved'): return {'rebuild': r}
    t1 = time.time(); n = 0
    while time.time() - t1 < 40:
        n = B.update_references()
        if n: break
        adsk.doEvents(); time.sleep(1.5)
    G.des().computeAll()
    doc = G.app().activeDocument
    ref = [x for x in doc.documentReferences if x.dataFile and x.dataFile.name.startswith('P12 ')][0]
    res = {}
    for st in (1.0, 0.5, 2.0, 0.25):
        ok, log = sweep_assembly(step=st); res['drive step %s' % st] = 'PASS ' + log[-1] if ok else log[-1]
    return {'version': ref.version, 'faces': r.get('faces'), 'volume_mm3': r.get('vol_after_mm3'), 'wall_between_slot_ends_mm': r.get('thinnest_wall_between_slot_ends_mm'), 'unhealthy': r.get('unhealthy'), 'sweeps': res}

"""G17Shift - drive the shift mechanism of "G17 Racer Assembly" the way the car does it (run from Utilities > Scripts and Add-Ins).

Type a gear (R, 1, 2 or 3), optionally followed by a number of motor turns to spin afterwards, e.g.  "3, 2".
What happens, detent by detent:  the engaged gear is released from the axle  ->  the cam turns 50 deg while both forks and
dog sleeves follow the cam law (leaving sleeve out first, arriving sleeve in second)  ->  the new gear is locked to the axle.
Then the motor joint is turned and everything follows through the motion links: all four gear pairs at their tooth ratios,
the axle, wheels and sleeves with the engaged gear.

Why a script: Fusion's motion links are linear and absolute, so they cannot express the cam's dwell-and-ramp law or
"this gear is engaged now"; the script sets those joint values consistently instead. Nothing is modelled or saved by it.
"""
import adsk.core, adsk.fusion, math, traceback

TH = {'R': 15.0, '1': 65.0, '2': 115.0, '3': 165.0}; ORDER = ['R', '1', '2', '3']
TARGET = {'A': {'R': 0, '1': 4, '2': 0, '3': -4}, 'B': {'R': 4, '1': 0, '2': -4, '3': 0}}      # sleeve travel in mm, + = toward the outboard gear
LOCK = {'1': 'G17 LOCK 1st (G1-axle)', '2': 'G17 LOCK 2nd (G2-axle)', '3': 'G17 LOCK 3rd (G3-axle)', 'R': 'G17 LOCK reverse (GR-axle)'}
GEAR_JOINT = {'1': 'G17 G1 on axle', '2': 'G17 G2 on axle', '3': 'G17 G3 on axle', 'R': 'G17 GR on axle'}
RATIO = {'1': '13:52 = 4.00', '2': '29:36 = 1.24', '3': '47:18 = 0.383', 'R': '17:17:41 = 2.41, reversed'}


def _blend(u, b=0.25):          # rev E9 cam law: blend 0.25, one movement = 28 deg
    if u <= 0: return 0.0
    if u >= 1: return 1.0
    vm = 1 / (1 - b)
    if u < b: return 0.5 * vm / b * u * u
    if u > 1 - b: return 1 - 0.5 * vm / b * (1 - u) ** 2
    return 0.5 * vm * b + vm * (u - b)


def disp(sl, th):
    th = max(TH['R'], min(TH['3'], th))
    for i in range(3):
        a, b = ORDER[i], ORDER[i + 1]
        if TH[a] <= th <= TH[b]:
            u = th - TH[a]; sa, sb = TARGET[sl][a], TARGET[sl][b]
            if sa == sb: return float(sa)
            if abs(sa) > abs(sb): return sa + (sb - sa) * _blend((u - 3) / 28)       # this sleeve leaves first
            return sa + (sb - sa) * _blend((u - 19) / 28)                             # this one arrives second
    return float(TARGET[sl]['3'])


def shift(design, gear, motor_turns=0.0, step_deg=1.0, animate=True):
    root = design.rootComponent; app = adsk.core.Application.get(); vp = app.activeViewport
    def J(name):
        j = root.asBuiltJoints.itemByName(name)
        if j is None: raise RuntimeError('joint "%s" not found - open G17 Racer Assembly first' % name)
        return j.jointMotion
    jc, jA, jB, jax, jin = J('G17 Shift cam (servo)'), J('G17 Fork A on rail'), J('G17 Fork B on rail'), J('G17 Rear axle'), J('G17 Input shaft (motor)')
    locks = {k: root.motionLinks.itemByName(n) for k, n in LOCK.items()}
    contact = design.isContactAnalysisEnabled
    if contact: design.isContactAnalysisEnabled = False
    th = TH['2'] + math.degrees(jc.rotationValue); cur = min(ORDER, key=lambda k: abs(TH[k] - th))
    i0, i1 = ORDER.index(cur), ORDER.index(gear)
    path = ORDER[i0:i1 + 1] if i1 >= i0 else ORDER[i1:i0 + 1][::-1]
    if abs(th - TH[cur]) < 0.5: path = path[1:]
    for g in path:
        for l in locks.values(): l.isSuppressed = True
        jax.rotationValue = J(GEAR_JOINT[g]).rotationValue          # turn the free axle until the arriving dogs face the pockets of gear g
        n = max(1, int(math.ceil(abs(TH[g] - th) / step_deg)))
        for i in range(1, n + 1):
            t = th + (TH[g] - th) * i / n
            jc.rotationValue = math.radians(t - TH['2']); jA.slideValue = -disp('A', t) * 0.1; jB.slideValue = (disp('B', t) + 4.0) * 0.1
            if animate: adsk.doEvents(); vp.refresh()
        th = TH[g]; locks[g].isSuppressed = False
    for k, l in locks.items(): l.isSuppressed = (k != gear)
    if motor_turns:
        start = jin.rotationValue; n = max(1, int(abs(motor_turns) * 72))
        for i in range(1, n + 1):
            jin.rotationValue = start + 2 * math.pi * motor_turns * i / n
            if animate: adsk.doEvents(); vp.refresh()
    if contact: design.isContactAnalysisEnabled = True
    return cur


def home(design):
    """Back to the as-built pose: 2nd gear engaged and every joint at zero (the pose the assembly was saved in)."""
    root = design.rootComponent
    shift(design, '2', 0.0, step_deg=5.0, animate=False)
    locks = [root.motionLinks.itemByName(n) for n in LOCK.values()]
    for l in locks: l.isSuppressed = True
    for name in ('G17 Input shaft (motor)', 'G17 Rear axle', 'G17 Front roller 1', 'G17 Front roller 2'):
        m = root.asBuiltJoints.itemByName(name).jointMotion; v = m.rotationValue
        n = max(1, int(abs(math.degrees(v)) / 30) + 1)
        for i in range(1, n + 1): m.rotationValue = v * (1 - i / n)       # unwind in small steps so the linked gears follow
    root.motionLinks.itemByName(LOCK['2']).isSuppressed = False


def run(context):
    ui = None
    try:
        app = adsk.core.Application.get(); ui = app.userInterface
        design = adsk.fusion.Design.cast(app.activeProduct)
        if not design:
            ui.messageBox('Open "G17 Racer Assembly" first.'); return
        text, cancelled = ui.inputBox('Gear (R, 1, 2, 3) and optional motor turns to spin afterwards, e.g.  3, 2     (H = back to the saved pose)', 'G17 shift', '3, 2')
        if cancelled: return
        parts = [p.strip() for p in text.replace(';', ',').split(',') if p.strip()]
        gear = parts[0].upper(); turns = float(parts[1]) if len(parts) > 1 else 0.0
        if gear in ('H', 'HOME'):
            home(design); ui.messageBox('Back in the as-built pose: 2nd gear, all joints at zero.'); return
        if gear not in TH: raise ValueError('gear must be R, 1, 2 or 3')
        was = shift(design, gear, turns)
        ui.messageBox('%s  ->  %s   (%s)\nDrag a wheel or the input gear now: the whole drivetrain follows in this gear.' % (was, gear, RATIO[gear]))
    except Exception:
        if ui: ui.messageBox('G17Shift failed:\n' + traceback.format_exc())

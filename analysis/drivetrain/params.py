"""Group 17 three-speed car: master parameters + derived geometry. Units: mm, g, N, USD.
Frame: X forward, Y from inner face of LEFT side plate toward the right, Z up. Origin on rear-axle axis."""
import math, json

P = {}
# ---------------- measured kit interfaces (from the imported CAD) ----------------
KIT = dict(
    tire_od=67.2, tire_w=26.0, hub_protrude=5.03, wheel_bore_d=5.34, wheel_bore_depth=25.5,
    motor_len_short=16.2, motor_len_housing=36.9, motor_len_can=54.3, motor_w=22.45, motor_t=18.7,
    motor_boss_L=2.5, motor_boss_R=2.0, stub_L=8.5, stub_R=8.3, stub_d=5.35, stub_flat=3.6, stub_hole=1.8,
    motor_mount_dx=20.4, motor_mount_dz=8.7, motor_nub_dx=11.2, motor_nub_d=4.0,
    servo_body=(23.0, 12.4, 22.6), servo_tab_span=32.4, servo_tab_hole_pitch=27.8, servo_tab_top=18.3,
    servo_shaft_above_tab=11.45, servo_horn_above_tab=13.45, servo_shaft_offset=5.0,
    batt=(57.8, 48.4, 29.3), uno=(68.4, 53.7, 14.5), shield=(57.0, 57.0, 19.5), l298=(43.5, 43.5, 29.5),
    l298_holes=36.8, caster_h=34.5,
)
P['kit'] = KIT
R_TIRE = KIT['tire_od'] / 2
P['r_tire'] = R_TIRE
P['z_ground'] = -R_TIRE

# ---------------- gears ----------------
M = 1.0
C = 32.6            # 32.5 nominal + 0.10 backlash allowance
S = 65
gears = {
    '1': dict(driver=13, driven=52, xd=+0.3, xn=-0.3),
    '2': dict(driver=29, driven=36, xd=0, xn=0),
    '3': dict(driver=47, driven=18, xd=0, xn=0),
    'R': dict(driver=17, driven=41, idler=17, xd=0, xn=0),
}
for k, g in gears.items():
    g['ratio'] = g['driven'] / g['driver']
    g['r_tip_driver'] = (g['driver'] + 2) / 2 * M + g['xd'] * M
    g['r_tip_driven'] = (g['driven'] + 2) / 2 * M + g['xn'] * M
    g['r_p_driver'] = g['driver'] * M / 2
    g['r_p_driven'] = g['driven'] * M / 2
P['gears'] = gears; P['module'] = M; P['C'] = C
B_DRIVEN, B_DRIVER = 6.0, 5.0
# idler location (axle at origin, input on +X)
d_in_id = (gears['R']['driver'] + gears['R']['idler']) / 2 * M + 0.05
d_id_ax = (gears['R']['idler'] + gears['R']['driven']) / 2 * M + 0.05
xi = (d_id_ax**2 - d_in_id**2 + C**2) / (2 * C)
zi = math.sqrt(d_id_ax**2 - xi**2)
P['idler'] = dict(x=round(xi, 2), z=round(zi, 2), r_tip=(gears['R']['idler'] + 2) / 2)
P['r_gap_tip'] = round(C - gears['R']['r_tip_driver'] - gears['R']['r_tip_driven'], 2)

# ---------------- dog clutch ----------------
DOG = dict(h=3.0, clear=1.0, stroke=4.0, body=7.2, flange_t=2.0, groove_w=3.2, flange_od=22.0, groove_od=16.0,
           r_in=7.2, r_out=10.2, n=3, dog_deg=40, window_deg=80, pocket_depth=3.3, g3_dog_h=3.3,
           carrier_af=11.0, sleeve_af=11.25, axle_af=6.35, axle_ac=7.33)
P['dog'] = DOG

# ---------------- Y stack along the axle ----------------
flange = 1.1; boss = 1.0
y = {}
y['G1'] = (flange + boss, flange + boss + B_DRIVEN)
zoneA = DOG['clear'] + DOG['h'] + DOG['body'] + DOG['h'] + DOG['clear'] + DOG['g3_dog_h']
y['G3'] = (y['G1'][1] + zoneA, y['G1'][1] + zoneA + B_DRIVEN)
yA = y['G1'][1] + DOG['clear'] + DOG['h'] + DOG['body'] / 2
drv = lambda rng: (rng[0] + 0.5, rng[1] - 0.5)
y['D1'] = drv(y['G1']); y['D3'] = drv(y['G3'])
gap_motor = 3.2
motor_L = y['D3'][1] + gap_motor
motor_R = motor_L + KIT['motor_t']
mid_t = 3.0
y['MID'] = (motor_R, motor_R + mid_t)
y['D2'] = (y['MID'][1] + 1.5, y['MID'][1] + 1.5 + B_DRIVER)
y['G2'] = (y['D2'][0] - 0.5, y['D2'][1] + 0.5)
zoneB = DOG['clear'] + DOG['h'] + DOG['body'] + DOG['h'] + DOG['clear']
y['GR'] = (y['G2'][1] + zoneB, y['G2'][1] + zoneB + B_DRIVEN)
y['DR'] = drv(y['GR'])
yB = y['G2'][1] + DOG['clear'] + DOG['h'] + DOG['body'] / 2
W = y['GR'][1] + boss + flange
P['y'] = {k: (round(a, 2), round(b, 2)) for k, (a, b) in y.items()}
P['W'] = round(W, 2); P['yA'] = round(yA, 2); P['yB'] = round(yB, 2)
P['motor_y'] = (round(motor_L, 2), round(motor_R, 2))
P['zoneA'] = round(zoneA, 2); P['zoneB'] = round(zoneB, 2)
P['yc'] = round((yA + yB) / 2, 2)

# axle
brg = dict(d=6, D=13, B=5, Df=15, Bf=1.1, name='F686ZZ')
P['brg'] = brg
plate_t = 3.0; plate_boss = 2.0
journal = brg['B'] - brg['Bf'] + 0.0 + 1.5 + brg['Bf']      # bearing width + gap to hub
seat = 20.0
hex_len = W - 2 * flange
axle_len = hex_len + 2 * (brg['B'] + 1.5 + seat)
P['axle'] = dict(hex_len=round(hex_len, 1), journal_d=6.0, journal_len=brg['B'] + 1.5, seat_d=5.35, seat_flat=3.6,
                 seat_len=seat, total=round(axle_len, 1))
hub_face = -(brg['B'] - flange) - 1.5
tire_in = hub_face - KIT['hub_protrude']
tire_out = tire_in - KIT['tire_w']
P['wheel_y'] = dict(hub_face=round(hub_face, 2), tire_in=round(tire_in, 2), tire_out=round(tire_out, 2))
P['overall_w'] = round(W - 2 * tire_out, 1)
P['track'] = round(W - 2 * (tire_in - KIT['tire_w'] / 2), 1)
P['plate_t'] = plate_t

# ---------------- X/Z layout ----------------
L = dict(
    x_in=C, wheelbase=125.0, roller_r=15.0, roller_w=6.5,
    x_rear=-46.0, x_front=145.4, x_plate_front=143.0,
    z_skid=-R_TIRE + 4.0, z_belly=-R_TIRE + 12.0,
    floor=( -R_TIRE + 12.0, -R_TIRE + 14.4), floor_x=(38.0, 147.0),
    edeck=(11.5, 13.5), edeck_x=(40.0, 147.0),
    top=(50.0, 52.0), top_x=(-46.0, 112.0), pad=(52.0, 62.0), pad_x=(10.0, 80.0), pad_y=60.0,
    rail=(-14.0, 29.5), cam_z=(36.0, 40.0), cam_r0=18.0, cam_R=27.0, pin_d=3.0,
    batt_x=(92.0, 140.4), l298_x=(40.5, 84.0), uno_x=(86.5, 140.2),
    mid_x=(14.0, 92.0),
    tray_x=(7.6, 82.4), tray_yh=32.4, tray_z=(52.0, 70.0), tray_wall=1.6,
)
L['z_floor_top'] = L['floor'][1]
L['batt_z'] = (L['floor'][1], L['floor'][1] + KIT['batt'][2])
tab_top = L['cam_z'][1] + 1.4 - KIT['servo_horn_above_tab']      # Rev E: the horn sits on top of the cam disc
L['servo_tab_top'] = round(tab_top, 2)
L['servo_z'] = (round(tab_top - KIT['servo_tab_top'], 2), round(tab_top + 4.3, 2))
L['servo_x'] = (L['rail'][0] - (KIT['servo_body'][0] - 6.5), L['rail'][0] + 6.5)
P['L'] = L
P['height'] = round(L['pad'][1] + R_TIRE, 1)          # Rev E2: the pad top is the highest point (tray replaced by a low clamp ring)
P['length'] = L['x_front'] - L['x_rear']

# ---------------- shift cam ----------------
TH = {'R': 15.0, '1': 65.0, '2': 115.0, '3': 165.0}
P['theta'] = TH
CAM_B, CAM_BETA, CAM_LEAVE, CAM_ARRIVE = 0.25, 28.0, 3.0, 19.0          # Rev E9 (was 0.15, 24, 4, 22): wall radius >= 0.95 mm, pressure angle 36.7 deg
def blend(u, b=CAM_B):
    """0..1 linear ramp with parabolic blends (trapezoidal velocity)."""
    if u <= 0: return 0.0
    if u >= 1: return 1.0
    vmax = 1 / (1 - b)
    if u < b: return 0.5 * vmax / b * u * u
    if u > 1 - b: return 1 - 0.5 * vmax / b * (1 - u) ** 2
    return 0.5 * vmax * b + vmax * (u - b)
# sleeve displacement targets (mm, + = toward the OUTBOARD gear of that sleeve)
TARGET = {'A': {'R': 0, '1': +4, '2': 0, '3': -4},      # A outboard = G1, inboard = G3
          'B': {'R': +4, '1': 0, '2': -4, '3': 0}}      # B outboard = GR, inboard = G2
ORDER = ['R', '1', '2', '3']
def disp(sl, th):
    th = max(TH['R'], min(TH['3'], th))
    for i in range(3):
        a, b = ORDER[i], ORDER[i + 1]
        t0 = TH[a]
        if t0 <= th <= TH[b]:
            u = th - t0
            sa, sb = TARGET[sl][a], TARGET[sl][b]
            if sa == sb: return float(sa)
            if abs(sa) > abs(sb):   # this sleeve disengages first: 3..31 deg
                return sa + (sb - sa) * blend((u - CAM_LEAVE) / CAM_BETA)
            return sa + (sb - sa) * blend((u - CAM_ARRIVE) / CAM_BETA)  # engages second: 19..47 deg
    return float(TARGET[sl][ORDER[-1]])
P['cam_check'] = {}
worst = 99; maxpa = 0
for i in range(0, 1501):
    th = TH['R'] + i * 0.1
    a, b = disp('A', th), disp('B', th)
    eng = sum(1 for d in (a, b) if abs(d) > DOG['clear'] + 1e-9)       # dogs overlapping
    if eng > 1: worst = -1
    da = (disp('A', th + 0.05) - disp('A', th - 0.05)) / math.radians(0.1)
    db = (disp('B', th + 0.05) - disp('B', th - 0.05)) / math.radians(0.1)
    for d, dd in ((a, da), (b, db)):
        r = L['cam_r0'] + d
        maxpa = max(maxpa, math.degrees(math.atan(abs(dd) / r)))
P['cam_check'] = dict(double_engagement=(worst == -1), max_pressure_angle=round(maxpa, 1))

def jround(o):
    if isinstance(o, float): return round(o, 3)
    if isinstance(o, dict): return {k: jround(v) for k, v in o.items()}
    if isinstance(o, (list, tuple)): return [jround(v) for v in o]
    return o

if __name__ == '__main__':
    print(json.dumps(jround({k: P[k] for k in ('y', 'W', 'yA', 'yB', 'yc', 'motor_y', 'zoneA', 'zoneB', 'axle', 'wheel_y', 'overall_w', 'track', 'idler', 'r_gap_tip', 'height', 'length', 'cam_check')}), indent=1))
    print('servo', L['servo_x'], L['servo_z'], 'tab top', L['servo_tab_top'])
    for k, g in gears.items():
        print(k, g['driver'], ':', g['driven'], 'ratio', round(g['ratio'], 3), 'tips', g['r_tip_driver'], g['r_tip_driven'])
    # clearance checks
    chk = []
    chk.append(('G1 tip to ground', R_TIRE - gears['1']['r_tip_driven']))
    chk.append(('47T tip to ground', R_TIRE - gears['3']['r_tip_driver']))
    chk.append(('47T tip to floor top (needs slot if <0)', -gears['3']['r_tip_driver'] - L['floor'][1]))
    chk.append(('rail to G1 tip (hub r4.5)', math.hypot(*L['rail']) - gears['1']['r_tip_driven'] - 4.5))
    chk.append(('cam underside above G1 tip', L['cam_z'][0] - gears['1']['r_tip_driven']))
    chk.append(('servo body front to axle spacer r4.5', math.hypot(L['servo_x'][1], L['servo_z'][0]) - 4.5))
    chk.append(('M3 motor screw radius from input axis vs 47T tip', math.hypot(KIT['motor_mount_dx'], KIT['motor_mount_dz']) - 2.75 - gears['3']['r_tip_driver']))
    chk.append(('motor screw head Y gap to 47T', motor_L - 2.0 - y['D3'][1]))
    chk.append(('uno+shield+dupont top vs top deck', L['top'][0] - (L['edeck'][1] + 3 + 1.5 + 11.5 + 1.6 + 2.5 + 14)))
    chk.append(('L298N top vs top deck', L['top'][0] - (L['edeck'][1] + 3.3 + 26.2)))
    chk.append(('battery top vs e-deck underside', L['edeck'][0] - L['batt_z'][1]))
    chk.append(('battery width vs bay between roller ears', (W - 2 * (1.5 + L['roller_w'] + 1.0 + 2.5)) - KIT['batt'][0]))
    for n, v in chk: print(f'  {n:55s} {v:7.2f} mm')

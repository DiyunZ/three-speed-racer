"""Whole-car table for B01 and B02: holder force, crush, wheel forces, hinge strain. 2026-11-04. Screening: plastic-hinge rib curve, lumped car."""
import json
import numpy as np
from rib_beam import run
import drop_sim as D

SY = {'low': 11.2, 'mid': 3.73 / 0.25, 'high': 22.4}
K_F = 700.0                                                 # Sharingon wheel, wheel_fea.py
PADS = {'B01': (dict(a=.6, t0=.65, t1=.85), 327.0), 'B02': (dict(a=1.4, t0=.65, t1=.85), 274.0)}
HOLD = {'windows': (722.0, 564.0, 723.0), 'solid': (1300.0, 1010.0, 1140.0)}     # stiffness, F at FS 1 for 8+8 off centre (worst bound), F at FS 1 centred (worst bound)
rows = []
print('pad hinge rate holder  k_r | holder N  crush  car  ground | FS centre, FS 8+8 | front wheel N  rear side N | hinge strain at the crush')
for pad, (kw, L) in PADS.items():
    rr = {}
    for h, sy in SY.items():
        rr[h] = run(s_y=sy, dd=0.05, dmax=4.5, **kw)
    for h, sy in SY.items():
        for rate in (1.0, 1.3):
            for hold, (k_h, f88, f0) in HOLD.items():
                for k_r in (30.0, 80.0):
                    r = rr[h]
                    x = np.concatenate(([0.0], r[:, 0], [5.0, 6.0, 7.0, 7.5]))
                    Fe = r[-1, 1] * L * rate
                    F = np.concatenate(([0.0], r[:, 1] * L * rate, [Fe + 150.0, Fe + 1500.0, Fe + 9000.0, Fe + 30000.0]))
                    o = D.sim(x, F, m=1.0, k_h=k_h, k_r=k_r, k_f=K_F)
                    th = float(np.interp(min(o['x_pad'], 4.5), r[:, 0], r[:, 6]))
                    row = dict(pad=pad, hinge=h, rate=rate, holder=hold, k_r=k_r, F_holder=o['F_holder'], crush=o['x_pad'], car=o['y_car'], F_ground=o['F_ground'], FS0=f0 / o['F_holder'], FS88=f88 / o['F_holder'], F_front=o['F_front_wheel'], F_rear=o['F_rear_tyre'], strain=th / 2, rebound=o['rebound_mm'])
                    rows.append(row)
                    print('%s %-4s %.1f %-7s %3.0f | %5.0f %4.1f %4.1f %5.0f | %4.2f %4.2f | %4.0f %4.0f | %3.0f %%' % (pad, h, rate, hold, k_r, o['F_holder'], o['x_pad'], o['y_car'], o['F_ground'], f0 / o['F_holder'], f88 / o['F_holder'], o['F_front_wheel'], o['F_rear_tyre'], th / 2 * 100), flush=True)
json.dump(rows, open('final_table.json', 'w'), indent=1)
print('--- range by pad and holder')
for pad in PADS:
    for hold in HOLD:
        s = [q for q in rows if q['pad'] == pad and q['holder'] == hold]
        print(pad, hold, 'holder force %.0f-%.0f N; crush %.1f-%.1f; FS centre %.2f-%.2f; FS 8+8 %.2f-%.2f; front wheel %.0f-%.0f N' % (min(q['F_holder'] for q in s), max(q['F_holder'] for q in s), min(q['crush'] for q in s), max(q['crush'] for q in s), min(q['FS0'] for q in s), max(q['FS0'] for q in s), min(q['FS88'] for q in s), max(q['FS88'] for q in s), min(q['F_front'] for q in s), max(q['F_front'] for q in s)))
print('--- 3 kg, hinge mid, rate 1.3, solid floor, k_r 50')
for pad, (kw, L) in PADS.items():
    r = run(s_y=SY['mid'], dd=0.05, dmax=4.5, **kw)
    x = np.concatenate(([0.0], r[:, 0], [5.0, 6.0, 7.0, 7.5])); Fe = r[-1, 1] * L * 1.3
    F = np.concatenate(([0.0], r[:, 1] * L * 1.3, [Fe + 150.0, Fe + 1500.0, Fe + 9000.0, Fe + 30000.0]))
    o = D.sim(x, F, m=3.0, k_h=1300.0, k_r=50.0, k_f=K_F)
    print(pad, 'holder %.0f N crush %.1f car %.1f' % (o['F_holder'], o['x_pad'], o['y_car']))

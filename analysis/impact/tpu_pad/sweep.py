"""Rib shape sweep with rib_beam.run: force curve, first peak and energy per mm of rib, scaled to a whole pad of L mm of rib. 2026-11-04."""
import json, sys
import numpy as np
from rib_beam import run

G = 9.81
L = 327.0                                                   # B01: half perimeter of the section at z 4.75, area 250 mm2 = 0.76 mm wall x 327 mm
SY_MID = 3.73 / 0.25                                        # tension 11.2, compression 22.4: Mp = 3.73 t^2


def stats(r, Lr):
    d, P, W = r[:, 0], r[:, 1], np.cumsum(r[:, 1]) * (r[1, 0] - r[0, 0])
    return d, P * Lr, W * Lr


def report(name, r, Lr=L):
    d, F, W = stats(r, Lr)
    lim = d <= 4.5
    pk = F[lim].max(); dp = d[lim][F[lim].argmax()]
    F3 = F[(d >= 2.0) & (d <= 3.5)].mean()
    need = lambda m: m * G * (250.0 + d)
    i1 = np.argmax(W >= need(1)) if (W >= need(1)).any() else -1
    print('%-34s peak %5.0f N at %.2f mm; plateau 2-3.5 mm %5.0f N; W(4 mm) %4.2f J; 1 kg alone stops at %s' % (name, pk, dp, F3, np.interp(4.0, d, W) / 1000.0, ('%.2f mm' % d[i1]) if i1 >= 0 else '> 7 mm'), flush=True)


if __name__ == '__main__':
    print('B01 as drawn, S a0.6, t .65-.85, three hinge strengths (Mp = 2.8, 3.73, 5.6 t^2):')
    for sy in (11.2, SY_MID, 22.4):
        report('  hinge %.1f MPa' % sy, run(s_y=sy, dd=0.05, dmax=6.0))
    print('mesh check, hinge mid, n 97:')
    report('  n 97', run(s_y=SY_MID, dd=0.05, dmax=6.0, n=97))
    print('same material, other shapes, hinge mid:')
    for kind, a, t0, t1 in (('S', 1.0, .65, .85), ('S', 1.4, .65, .85), ('S', 1.8, .65, .85), ('C', 1.0, .65, .85), ('C', 1.5, .65, .85), ('C', 2.0, .65, .85), ('C', 2.5, .65, .85),
                            ('S', 0.6, .50, .65), ('S', 1.0, .50, .65), ('S', 1.4, .50, .65), ('S', 1.0, .45, .60), ('S', 1.4, .45, .60), ('S', 1.0, .55, .70), ('S', 1.4, .55, .70), ('C', 1.5, .50, .65), ('C', 2.0, .50, .65), ('C', 2.5, .50, .65), ('C', 2.0, .60, .60), ('C', 2.5, .60, .60)):
        report('  %s a%.1f t %.2f-%.2f' % (kind, a, t0, t1), run(kind=kind, a=a, t0=t0, t1=t1, s_y=SY_MID, dd=0.05, dmax=6.0))

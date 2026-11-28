"""BM4 durability: drop-path impact model for the Rev G car (springs in series, rigid ground).
Mass m falls h onto the TPU pad; pad (compression) -> top deck + transverse ribs (simply supported between the side plates)
-> side plates (upper band over the windows, leaning posts) -> skids/tyres -> ground (taken rigid: conservative for force)."""
import math
g, h = 9.81, 250.0                       # m/s^2, mm
E_PLA, SY_PLA = 2760.0, 28.1             # MPa, 25 % grid infill (course handout)
E_TPU = 26.0                             # MPa, TPU 95A tensile modulus (12-50 sensitivity)

def tsec(bf, tf, nw, tw, dw):
    """T-section: flange bf x tf on top, nw webs tw x dw below. Returns I, Z_bottom, Z_top, depth."""
    A1, y1 = bf * tf, tf / 2
    A2, y2 = nw * tw * dw, tf + dw / 2
    yb = (A1 * y1 + A2 * y2) / (A1 + A2)
    I = bf * tf**3 / 12 + A1 * (yb - y1)**2 + nw * tw * dw**3 / 12 + A2 * (y2 - yb)**2
    d = tf + dw
    return I, I / (d - yb), I / yb, d

def impact(m, k_list, W=None):
    W = m * g
    k = 1 / sum(1 / x for x in k_list)
    dst = W / k
    IF = 1 + math.sqrt(1 + 2 * h / dst)
    Fe = IF * W
    return dict(W=W, k=k, dst=dst, IF=IF, Fe=Fe, dmax=IF * dst)

L = 87.3                                 # span between side-plate inner faces (mm)
C_CONTACT = 52.15                        # weight face diameter (1 kg); used for 3 kg too (smaller face = larger moment)
T_PAD = 7.0                              # TPU under the 1 kg seat recess (z 52..59)
A_C = math.pi / 4 * C_CONTACT**2

def deck_case(dw, label):
    I, Zb, Zt, d = tsec(78.0, 2.0, 3, 2.4, dw)
    k_deck = 48 * E_PLA * I / L**3
    k_pad = E_TPU * A_C / T_PAD
    out = []
    for m in (1.0, 3.0):
        r = impact(m, [k_pad, k_deck])
        M = r['Fe'] * (L / 4 - C_CONTACT / 8)          # load spread over the contact width
        s = M / Zb
        # side plates: each takes Fe/2; band over window U2 (clear span 30.7, 9 deep x 3), fixed-fixed under q = Fe/2 / 78
        q = r['Fe'] / 2 / 78.0; Mb = q * 30.7**2 / 12; sb = Mb / (3 * 9**2 / 6)
        # leaning posts 5.5 x 3, 25 long, two posts per plate share Fe/2, Euler K = 1
        Pp = r['Fe'] / 4; Pcr = math.pi**2 * E_PLA * (5.5 * 3**3 / 12) / 25.0**2
        sp = Pp / (5.5 * 3)
        # pad compression stress
        sp_pad = r['Fe'] / A_C
        out.append(dict(m=m, **r, k_pad=k_pad, k_deck=k_deck, I=I, Zb=Zb, sig_deck=s, FS_deck=SY_PLA / s, sig_band=sb, FS_band=SY_PLA / sb,
                        P_post=Pp, Pcr=Pcr, FS_buck=Pcr / Pp, FS_post=SY_PLA / sp, sig_pad=sp_pad, eps_pad=r['dst'] * (r['k'] / k_pad) * r['IF'] / T_PAD))
    return label, out

for dw in (8.0, 12.0):
    lab, rows = deck_case(dw, 'ribs %g deep' % dw)
    print('==', lab, 'I=%.0f mm4 Zb=%.0f mm3 k_deck=%.0f N/mm k_pad=%.0f N/mm' % (rows[0]['I'], rows[0]['Zb'], rows[0]['k_deck'], rows[0]['k_pad']))
    for r in rows:
        print('  m=%g kg: dst=%.4f mm IF=%.1f Fe=%.0f N dmax=%.2f mm | deck %.0f MPa FS %.2f | band %.0f MPa FS %.2f | post buckle FS %.2f yield FS %.2f | pad %.2f MPa strain %.1f%%'
              % (r['m'], r['dst'], r['IF'], r['Fe'], r['dmax'], r['sig_deck'], r['FS_deck'], r['sig_band'], r['FS_band'], r['FS_buck'], r['FS_post'], r['sig_pad'], 100 * r['eps_pad']))

# energy view: what the deck can store elastically before yield, vs drop energy
for m in (1.0, 3.0): print('drop energy m=%g: %.2f J' % (m, m * g * 0.25))
# required series spring (soft element) so that the deck (ribs 12) stays at FS 1.5 / 1.0
I, Zb, Zt, d = tsec(78.0, 2.0, 3, 2.4, 12.0)
for FS in (1.0, 1.5):
    Fa = SY_PLA / FS * Zb / (L / 4 - C_CONTACT / 8)
    for m in (1.0, 3.0):
        W = m * g; n = Fa / W - 1; k = (n * n - 1) * W / (2 * h)
        print('FS %.1f: F_allow %.0f N, m=%g -> k_total %.1f N/mm, stroke %.1f mm' % (FS, Fa, m, k, Fa / k))

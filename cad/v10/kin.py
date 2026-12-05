"""Leg-plane kinematics for the leg skin. 2D coords (u forward, v down), hip H at (0,0). Dimensions from params.json / v8_legs.py."""
import numpy as np, math
C = np.array([-27.1, 1.5]); R_CR = 25.5; ROD = 70.926898; THIGH = 70.0; SHANK = 70.0; LA, LB = 31.0, 20.0
O_ROD_FACE, O_THIGH_FACE = 20.5, 1.0
def pose(th_deg, sh_deg):
    """thigh angle and shank angle from straight-down, + = forward. Returns dict of points or None if the four-bar can't reach."""
    th, sh = math.radians(th_deg), math.radians(sh_deg)
    K = THIGH*np.array([math.sin(th), math.cos(th)]); su = np.array([math.sin(sh), math.cos(sh)]); nr = np.array([-math.cos(sh), math.sin(sh)])
    F = K + SHANK*su; Pp = K + LA*su + LB*nr
    d = np.linalg.norm(Pp - C)
    if d > R_CR + ROD or d < abs(ROD - R_CR): return None
    a = (R_CR**2 - ROD**2 + d*d)/(2*d); h = math.sqrt(max(R_CR**2 - a*a, 0)); e = (Pp - C)/d; n = np.array([-e[1], e[0]])
    cands = [C + a*e + h*n, C + a*e - h*n]
    T = max(cands, key=lambda t: t[0])                      # rest branch: crank tip forward of the crank axis
    ca = math.degrees(math.atan2(T[1] - C[1], T[0] - C[0]))
    return dict(K=K, F=F, Pp=Pp, T=T, su=su, nr=nr, crank=ca, th=th_deg, sh=sh_deg)
if __name__ == '__main__':
    r = pose(15, -14); print('rest crank angle', round(r['crank'], 1), '(CAD 53.5)  T', r['T'].round(1), 'Pp', r['Pp'].round(1))
    # stations: s along the pushrod from T (front edge of the rod), r along the thigh from H (rear edge of the glue pad)
    S_A = [8, 20, 32, 44, 56]; R_B = [24, 33, 42, 51, 60]
    rows = []
    for th in np.arange(-12, 30.1, 3):
        for knee in np.arange(0, 50.1, 5):               # knee bend = thigh angle - shank angle
            p = pose(th, th - knee)
            if p is None or not (53.5 - 62 <= p['crank'] <= 53.5 + 62): continue
            ax = (p['Pp'] - p['T'])/ROD; pn = np.array([-ax[1], ax[0]]); td = p['K']/THIGH; tn = np.array([-td[1], td[0]])
            if pn[0] > 0: pn = -pn                        # pn points rearward
            if tn[0] > 0: tn = -tn
            d = [math.hypot(np.linalg.norm((p['T'] + ax*s - pn*5.5) - (td*rr + tn*4.5)), O_ROD_FACE - O_THIGH_FACE) for s, rr in zip(S_A, R_B)]
            rows.append((th, knee, p['crank'], *d))
    A = np.array(rows); print('poses', len(A), 'crank range', A[:, 2].min().round(0), A[:, 2].max().round(0))
    print('3D gap per station: min', A[:, 3:].min(0).round(1), 'max', A[:, 3:].max(0).round(1))
    rest = [r for r in rows if r[0] == 15 and r[1] == 30]; print('near rest (15, knee 30):', np.round(rest[0][3:], 1) if rest else None)
    W = A[(A[:, 0] >= 3) & (A[:, 0] <= 27) & (A[:, 1] >= 15) & (A[:, 1] <= 45)]
    print('walking-ish window (thigh 3..27, knee 15..45): min', W[:, 3:].min(0).round(1), 'max', W[:, 3:].max(0).round(1))

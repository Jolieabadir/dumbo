"""Dumbo leg kinematics: leg frames, forward kinematics, inverse kinematics and the four-bar knee.
Numbers come straight from the CAD scripts (params.json FB4 block, s3_legframe.py).  Lengths in mm, angles in deg unless noted.

Leg plane coordinates: u = forward along the pod (e_f), v = down (e_d), hip H at (0, 0).
  alpha = thigh angle from straight-down (+ = toward e_f)
  beta  = knee bend = thigh angle - shank angle (0 = straight leg, + = shank folds back)
URDF joint angles (0 = CAD rest pose: alpha 15, shank -14, crank 53.5):
  q_hip = 15 - alpha          q_knee = beta - 29          q_crank = phi - 53.5
"""
import numpy as np, math, json, os
P = json.load(open(os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'cad', 'params.json')))['FB4']
YAW, SPRAWL, HIP_Z = math.radians(20), math.radians(15), 54.1
THIGH = SHANK = 70.0
C = np.array(P['C']); R_CR = P['r']; ROD = P['L']; LA, LB = P['a'], P['b']
ALPHA0, SHANK0, PHI0 = P['thigh_deg'], P['shank_deg'], P['crank_rest']
BETA0 = ALPHA0 - SHANK0                                # 29 deg knee bend in the CAD rest pose
KNEE_Q_MIN, KNEE_Q_MAX = -29.0, 51.0                   # beta 0 (hyperextension stop on the thigh) .. 80 deg (crank travel runs out first)
CRANK_Q_MIN, CRANK_Q_MAX = -62.0, 62.0                 # servo travel used about the rest angle (kin.py)
MU_FOOT, MU_BALL = 0.9, 0.2                            # TPU pad on a hard floor; steel ball in its printed cup (dragging, not rolling freely)
FOOT_O = -11.0                                         # foot centre is 11 mm inboard of the leg plane

def leg_frame(fx, fy):
    """hip position and unit vectors (forward, outboard-normal, down) of a leg, robot coords. fx, fy = +-1 (front/rear, left/right)."""
    e_f = np.array((fx*math.cos(YAW), fy*math.sin(YAW), 0.0))
    e_o = np.array((-fx*math.sin(YAW), fy*math.cos(YAW), 0.0))
    e_d = np.array((e_o[0]*math.sin(SPRAWL), e_o[1]*math.sin(SPRAWL), -math.cos(SPRAWL)))
    e_o = np.array((e_o[0]*math.cos(SPRAWL), e_o[1]*math.cos(SPRAWL), math.sin(SPRAWL)))
    return np.array((fx*88.0, fy*90.0, HIP_Z)), e_f, e_o, e_d

# ---------------------------------------------------------------- forward kinematics
def fk_plane(alpha, beta):
    """(alpha, beta) -> knee and foot in the leg plane (u, v)."""
    a, s = math.radians(alpha), math.radians(alpha - beta)
    Kp = THIGH*np.array((math.sin(a), math.cos(a)))
    Fp = Kp + SHANK*np.array((math.sin(s), math.cos(s)))
    return Kp, Fp

def fk(fx, fy, alpha, beta):
    """foot centre in robot coordinates (mm) for one leg."""
    H, e_f, e_o, e_d = leg_frame(fx, fy); _, Fp = fk_plane(alpha, beta)
    return H + e_f*Fp[0] + e_d*Fp[1] + e_o*FOOT_O

# ---------------------------------------------------------------- inverse kinematics (2-link, closed form)
def ik_plane(u, v):
    """foot (u, v) in the leg plane -> (alpha, beta), knee folding backward. None if out of reach."""
    d2 = u*u + v*v; d = math.sqrt(d2)
    if d > THIGH + SHANK - 1e-6 or d < 1.0: return None
    cb = (d2 - THIGH**2 - SHANK**2)/(2*THIGH*SHANK)            # law of cosines: cos(beta)
    beta = math.acos(max(-1.0, min(1.0, cb)))
    # angle of the hip->foot line from straight-down, plus the interior angle at the hip (equal links -> beta/2)
    alpha = math.atan2(u, v) + math.atan2(SHANK*math.sin(beta), THIGH + SHANK*math.cos(beta))
    return math.degrees(alpha), math.degrees(beta)

# ---------------------------------------------------------------- four-bar: crank servo angle that gives a knee bend
def crank_for(alpha, beta):
    """crank angle phi (deg, from +u toward +v) that puts the knee at beta with the thigh at alpha. None if the loop can't close."""
    a, s = math.radians(alpha), math.radians(alpha - beta)
    Kp = THIGH*np.array((math.sin(a), math.cos(a))); su = np.array((math.sin(s), math.cos(s))); nr = np.array((-math.cos(s), math.sin(s)))
    Pp = Kp + LA*su + LB*nr                                    # pushrod lug on the shank
    d = np.linalg.norm(Pp - C)
    if d > R_CR + ROD or d < abs(ROD - R_CR): return None
    x = (R_CR**2 - ROD**2 + d*d)/(2*d); h = math.sqrt(max(R_CR**2 - x*x, 0.0)); e = (Pp - C)/d; n = np.array((-e[1], e[0]))
    T = max((C + x*e + h*n, C + x*e - h*n), key=lambda t: t[0])       # rest branch: crank tip forward of the crank axis
    return math.degrees(math.atan2(T[1] - C[1], T[0] - C[0])), T, Pp

def rod_angle(T, Pp): return math.degrees(math.atan2(Pp[1] - T[1], Pp[0] - T[0]))
_r0 = crank_for(ALPHA0, BETA0); ROD_ANG0 = rod_angle(_r0[1], _r0[2])

def joint_targets(alpha, beta):
    """(alpha, beta) -> URDF joint angles in rad: hip, knee, crank, pushrod (pushrod relative to the crank)."""
    r = crank_for(alpha, beta)
    if r is None: raise ValueError(f'four-bar cannot reach alpha={alpha:.1f} beta={beta:.1f}')
    phi, T, Pp = r
    q_c = phi - PHI0
    if not (CRANK_Q_MIN <= q_c <= CRANK_Q_MAX and -30 <= ALPHA0 - alpha <= 30 and KNEE_Q_MIN <= beta - BETA0 <= KNEE_Q_MAX):
        raise ValueError(f'servo limit: alpha={alpha:.1f} beta={beta:.1f} crank={q_c:.1f}')
    q_r = (rod_angle(T, Pp) - ROD_ANG0) - q_c
    q_r = (q_r + 180) % 360 - 180
    return tuple(math.radians(x) for x in (ALPHA0 - alpha, beta - BETA0, q_c, q_r))

def coupling(alpha, beta, h=0.05):
    """partial derivatives of the knee bend w.r.t. the two servo angles: (d beta / d phi at fixed alpha, d beta / d alpha at fixed phi).
    Used to turn (hip-joint torque, knee-joint torque) into (hip servo torque, crank servo torque) by virtual work."""
    def f(a, b):
        r = crank_for(a, b)
        if r is None: raise ValueError('four-bar limit')
        return r[0]
    dphi_db = (f(alpha, beta + h) - f(alpha, beta - h))/(2*h)
    dphi_da = (f(alpha + h, beta) - f(alpha - h, beta))/(2*h)
    return 1.0/dphi_db, -dphi_da/dphi_db

if __name__ == '__main__':
    print('rest: crank', round(crank_for(ALPHA0, BETA0)[0], 2), '(CAD 53.5)')
    for a, b in [(15, 29), (0, 0), (0, 10), (0, 20), (0, 30), (0, 45), (0, 60), (-20, 10), (20, 10), (25, 50), (-25, 50), (30, 0), (-30, 0)]:
        r = crank_for(a, b); print(a, b, None if r is None else round(r[0] - PHI0, 1), fk_plane(a, b)[1].round(1), ik_plane(*fk_plane(a, b)[1]))
    print('coupling at (0, 20):', coupling(0, 20))
    for fx, fy, t in ((1, 1, 'FL'), (1, -1, 'FR'), (-1, 1, 'RL'), (-1, -1, 'RR')): print(t, 'rest foot', fk(fx, fy, ALPHA0, BETA0).round(1), 'stand foot', fk(fx, fy, 0, 20).round(1))

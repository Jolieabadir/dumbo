"""Shared v9 frame maths (robot coords, mm) reproduced from dumbo_build/v9_frame.py + s3_legframe.py."""
import numpy as np, math, json
U = '/mnt/user-data/uploads/Downloads/'
P_ = json.load(open(U + 'dumbo_build/params.json')); Cu, Cv = P_['FB4']['C']; SH = P_['SH_END']
YAW, SPRAWL, HIP_Z = math.radians(20), math.radians(15), 54.1
FT, FB = 56.0, 52.0; EA, EB = 145.0, 100.0
LS, WS = 40.0, 20.14; OC0, OC1 = -48.5, -8.5
LEGS = ((1, 1, "FL"), (1, -1, "FR"), (-1, 1, "RL"), (-1, -1, "RR"))
DECK_SCREWS_REL = [(38.0, 62.0), (20.0, 62.0), (69.0, 4.0)]
SPLICE_REL = [(110.0, 5.0)]

def leg_frame(fx, fy):
    e_f = np.array((fx*math.cos(YAW), fy*math.sin(YAW), 0.0))
    e_o = np.array((-fx*math.sin(YAW), fy*math.cos(YAW), 0.0))
    e_d = np.array((e_o[0]*math.sin(SPRAWL), e_o[1]*math.sin(SPRAWL), -math.cos(SPRAWL)))
    e_o = np.array((e_o[0]*math.cos(SPRAWL), e_o[1]*math.cos(SPRAWL), math.sin(SPRAWL)))
    return np.array((fx*88.0, fy*90.0, HIP_Z)), e_f, e_o, e_d

def cage_dims():
    hu = WS/2 + 0.6; vt = -(LS - SH) - 0.6; vb = SH + 0.6; uF, uR = hu, Cu - hu; vtop = min(vt, Cv + vt); t = 2.5
    return hu, vt, vb, uF, uR, vtop, t

def flange_pts(fx, fy):
    H, e_f, e_o, e_d = leg_frame(fx, fy); hu, vt, vb, uF, uR, vtop, t = cage_dims()
    Q = lambda u, v, o: H + e_f*u + e_d*v + e_o*o
    fl_u0, fl_u1 = uR - t - 8, uF + t + 12
    eh = np.array((e_f[0], e_f[1], 0.0)); nh = np.array((-e_f[1], e_f[0], 0.0))
    if nh[0]*e_o[0] + nh[1]*e_o[1] < 0: nh = -nh
    Qc = Q((fl_u0 + fl_u1)/2, 0, 0); half = (fl_u1 - fl_u0)/2
    return [(Qc[0] + eh[0]*a + nh[0]*nn, Qc[1] + eh[1]*a + nh[1]*nn) for a, nn in ((-half + 4.8, -60.0), (half - 4, -55.0))]

def mantle_pt(fx, fy):
    return (fx*145*math.cos(math.radians(15))*0.966, fy*100*math.sin(math.radians(15))*0.966)

# leg-plane frames shared by v8 scripts (same math as v4_legs.py). exec after s3_lib.
YAW = math.radians(20); SPRAWL = math.radians(15); HIP_Z = 54.1
def leg_frame(fx, fy):
    e_f = (fx*math.cos(YAW), fy*math.sin(YAW), 0.0)
    e_o = (-fx*math.sin(YAW), fy*math.cos(YAW), 0.0)
    # keep v4 convention exactly
    e_d = (e_o[0]*math.sin(SPRAWL), e_o[1]*math.sin(SPRAWL), -math.cos(SPRAWL))
    # true leg-plane normal: tilt the shaft axis up by the sprawl so pins are perpendicular to the (e_f, e_d) plane
    e_o = (e_o[0]*math.cos(SPRAWL), e_o[1]*math.cos(SPRAWL), math.sin(SPRAWL))
    H = (fx*88.0, fy*90.0, HIP_Z)
    return H, e_f, e_o, e_d
def LP(base, e_f, e_d, u, v, e_o=None, o=0.0):
    p = tuple(base[i] + e_f[i]*u + e_d[i]*v for i in range(3))
    if e_o is not None: p = tuple(p[i] + e_o[i]*o for i in range(3))
    return p
LEGS = ((1,1,"FL"),(1,-1,"FR"),(-1,1,"RL"),(-1,-1,"RR"))

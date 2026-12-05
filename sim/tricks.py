"""Dumbo tricks (hand-coded).  Every trick is a function t -> {leg: (alpha, beta)} like the gaits in dumbo_sim.py.
alpha = thigh angle from straight down (deg), beta = knee bend (deg).  Limits: alpha -15..45, beta 0..80."""
import math, sys, json
import numpy as np
import dumbo_sim as S
from dumbo_sim import LEGS, PHASES

STAND = (4.0, 25.0)
def fit(a, b):
    """clamp (alpha, beta) into what the four-bar and the servos can reach (measured: beta from about alpha+10 up to 70)."""
    a = max(-15.0, min(45.0, a)); lo = max(1.0, a + 11.0) if a > -8 else 1.0
    return (a, max(lo, min(70.0, b)))
def smooth(x): x = max(0.0, min(1.0, x)); return 0.5 - 0.5*math.cos(math.pi*x)
def keyframes(t, keys):
    """keys = [(time, {leg: (alpha, beta)})]; cosine blend between neighbours."""
    if t <= keys[0][0]: return dict(keys[0][1])
    for (t0, p0), (t1, p1) in zip(keys, keys[1:]):
        if t <= t1:
            w = smooth((t - t0)/(t1 - t0))
            return {k: (p0[k][0] + w*(p1[k][0] - p0[k][0]), p0[k][1] + w*(p1[k][1] - p0[k][1])) for k in p0}
    return dict(keys[-1][1])
def pose(FL=STAND, FR=STAND, RL=STAND, RR=STAND): return dict(FL=fit(*FL), FR=fit(*FR), RL=fit(*RL), RR=fit(*RR))
def allp(a, b): return pose((a, b), (a, b), (a, b), (a, b))

# ---- spin in place: trot where the left legs sweep backward-to-forward and the right legs the other way
def spin(t, f=2.5, A=10.0, B=15.0, alpha0=4.0, beta0=25.0, direction=1.0, pattern='trot', rear_up=0.0, **kw):
    """pattern 'trot': diagonal pairs.  'bound': front pair together, then rear pair (each pair turns the body about its own pivot).
    rear_up > 0: rear knees stay bent by that much, so only the front pair drives and the body rides on the caster balls."""
    out = {}
    for fx, fy, tag in LEGS:
        th = 2*math.pi*(f*t + PHASES[pattern][tag]); c = math.cos(th)
        if rear_up and fx < 0: out[tag] = fit(alpha0, beta0 + rear_up); continue
        out[tag] = fit(alpha0 + fx*(-fy*direction)*A*math.sin(th), beta0 + B*max(0.0, c))
    return out

def sit(t, hold=1.5, **kw):
    P = pose(FL=(kw.get('af', 0), 11), FR=(kw.get('af', 0), 11), RL=(kw.get('ar', 5), 70), RR=(kw.get('ar', 5), 70))
    return keyframes(t, [(0.3, allp(*STAND)), (1.3, P), (1.3 + hold, P), (2.3 + hold, allp(*STAND))])
def bow(t, hold=1.2, **kw):
    P = pose(FL=(kw.get('af', 5), 70), FR=(kw.get('af', 5), 70), RL=(kw.get('ar', 0), 11), RR=(kw.get('ar', 0), 11))
    return keyframes(t, [(0.3, allp(*STAND)), (1.2, P), (1.2 + hold, P), (2.1 + hold, allp(*STAND))])
def pushups(t, f=1.0, lo=70.0, hi=16.0, **kw):
    b = hi + (lo - hi)*(0.5 - 0.5*math.cos(2*math.pi*f*max(0.0, t - 0.3)))
    return allp(4.0, b)
def liedown(t, hold=1.5, **kw):
    P = allp(kw.get('a', 0), 70)
    return keyframes(t, [(0.3, allp(*STAND)), (1.5, P), (1.5 + hold, P), (2.7 + hold, allp(*STAND))])
def wiggle(t, f=1.5, amp=22.0, **kw):
    """roll sway: left knees bend while right knees straighten, then swap."""
    w = smooth((t - 0.2)/0.5)*smooth((kw.get('T', 5.0) - 0.3 - t)/0.5); s = amp*w*math.sin(2*math.pi*f*t)
    return pose(FL=(4, 40 + s), RL=(4, 40 + s), FR=(4, 40 - s), RR=(4, 40 - s))
def nod(t, f=0.8, amp=14.0, **kw):
    """pitch rock: front knees bend while rear knees straighten."""
    w = smooth((t - 0.2)/0.5)*smooth((kw.get('T', 5.0) - 0.3 - t)/0.5); s = amp*w*math.sin(2*math.pi*f*t)
    return pose(FL=(4, 40 + s), FR=(4, 40 + s), RL=(4, 40 - s), RR=(4, 40 - s))
def taps(t, f=3.0, B=15.0, **kw):
    out = {}
    for fx, fy, tag in LEGS:
        c = math.cos(2*math.pi*(f*t + PHASES['trot'][tag])); out[tag] = (4.0, 25.0 + B*max(0.0, c))
    return out
def wave(t, f=2.0, lean=14.0, n=3, **kw):
    """shift weight back and to the left by bending RL most, then lift FR and wave it."""
    lean_p = pose(FL=(2, 14), FR=(2, 30), RL=(8, 25 + 2*lean), RR=(8, 25 + lean))
    up = dict(lean_p, FR=fit(-12, 70))
    keys = [(0.3, allp(*STAND)), (1.1, lean_p), (1.6, up)]; tt = 1.6
    for i in range(n):
        keys += [(tt + 0.25/f*2, dict(lean_p, FR=fit(25, 62))), (tt + 0.5/f*2, up)]; tt += 0.5/f*2
    keys += [(tt + 0.5, lean_p), (tt + 1.3, allp(*STAND))]
    return keyframes(t, keys)
def twist(t, f=1.0, A=12.0, **kw):
    """feet planted: left legs sweep back while right legs sweep forward, body yaws under the shell."""
    w = smooth((t - 0.2)/0.5)*smooth((kw.get('T', 5.0) - 0.3 - t)/0.5); s = A*w*math.sin(2*math.pi*f*t)
    out = {}
    for fx, fy, tag in LEGS: out[tag] = fit(4.0 + fx*fy*s, 30.0)
    return out

TRICKS = dict(spin=spin, sit=sit, bow=bow, pushups=pushups, liedown=liedown, wiggle=wiggle, nod=nod, taps=taps, wave=wave, twist=twist)

def trial(name, T=5.0, casters='none', frames=None, cam=None, **kw):
    d = S.Dumbo(casters=casters, shell=True)
    g = TRICKS[name]; kw2 = dict(kw, T=T)
    cb = (lambda dd: frames.append(dd.render(*cam))) if frames is not None else None
    try: log = d.run(lambda t, **k: g(t, **kw2), T, frame_cb=cb)
    except ValueError as e: d.close(); return dict(name=name, error=str(e))
    d.close()
    t = np.array([r['t'] for r in log]); com = np.array([r['com'] for r in log]); rpy = np.array([r['rpy'] for r in log])
    yaw = np.unwrap(rpy[:, 2]); m = t >= 1.0
    return dict(name=name, casters=casters, yaw_rate=float(np.degrees((yaw[-1] - yaw[m][0])/(t[-1] - t[m][0]))), yaw_total=float(np.degrees(yaw[-1] - yaw[0])),
                tilt=float(np.degrees(np.abs(rpy[:, :2]).max())), roll_rng=float(np.degrees(np.ptp(rpy[:, 0]))), pitch_rng=float(np.degrees(np.ptp(rpy[:, 1]))),
                z_min=float(com[:, 2].min()*1000), z_max=float(com[:, 2].max()*1000), drift=float(np.hypot(*(com[-1, :2] - com[0, :2]))*1000),
                end_tilt=float(np.degrees(np.abs(rpy[-1, :2]).max())))

if __name__ == '__main__':
    for n in sys.argv[1:] or TRICKS:
        print(json.dumps({k: (round(v, 1) if isinstance(v, float) else v) for k, v in trial(n, casters='none').items()}))

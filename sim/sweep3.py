from dumbo_sim import *
import json
def trial(gait='sine', T=10.0, casters='up', env='flat', mu_ball=None, caster_z=None, **kw):
    d = Dumbo(env=env, casters=casters, mu_ball=mu_ball, caster_z=caster_z); d.light = True
    try: log = d.run(gait, T, **kw)
    except ValueError: d.close(); return None
    d.close()
    t = np.array([r['t'] for r in log]); com = np.array([r['com'] for r in log]); rp = np.degrees(np.abs(np.array([r['rpy'] for r in log])[:, :2]).max())
    a = (t >= 2) & (t < 6); b = t >= 6
    v1 = (com[a][-1, 0] - com[a][0, 0])/4; v2 = (com[b][-1, 0] - com[b][0, 0])/(t[b][-1] - t[b][0])
    return dict(v=(com[-1, 0] - com[t >= 2][0, 0])/(T - 2), v1=v1, v2=v2, tilt=rp, zpp=float(np.ptp(com[t > 1, 2])), drift=float(abs(com[-1, 1])))
if __name__ == '__main__':
    rng = np.random.default_rng(1); res = []
    for i in range(160):
        kw = dict(f=rng.uniform(1.5, 3.5), A=rng.uniform(5, 13), B=rng.uniform(6, 20), beta0=rng.uniform(16, 34), alpha0=rng.uniform(-3, 6))
        r = trial(**kw)
        if r and r['tilt'] < 9 and abs(r['v1'] - r['v2']) < 0.2*abs(r['v']) and r['zpp'] < 0.015: res.append((r['v'], kw, r))
    res.sort(key=lambda x: -x[0])
    for v, kw, r in res[:10]: print(round(v, 3), {k: round(x, 2) for k, x in kw.items()}, {k: round(float(x), 3) for k, x in r.items()})
    print(len(res)); json.dump([(v, kw, r) for v, kw, r in res[:10]], open('out/sweep3.json', 'w'), default=float)

from sweep3 import *
import sys
mode = sys.argv[1]; seed = int(sys.argv[2]); n = int(sys.argv[3]); rng = np.random.default_rng(seed); res = []
for i in range(n):
    if mode == 'sinewide':
        g, cz, kw = 'sine', None, dict(f=rng.uniform(2.4, 4.2), A=rng.uniform(10, 16.5), B=rng.uniform(8, 22), beta0=rng.uniform(20, 30), alpha0=rng.uniform(-7, 5))
    elif mode.startswith('pounce'):          # pounce_<pattern>_<mu>
        _, pat, mu = mode.split('_'); cz = None
        g, kw = 'pounce', dict(f=rng.uniform(0.9, 2.6), stride=rng.uniform(40, 85), u0=rng.uniform(-34, -8), v_top=rng.uniform(123, 131), press=rng.uniform(0, 9), lift=rng.uniform(8, 18), hold=rng.uniform(3, 8), push=rng.uniform(0.08, 0.3), ret=rng.uniform(0.12, 0.35), pattern=pat)
    else:                                   # ik_<mm>: IK trot with a flat stance, casters pinned <mm> above fully down
        mm = float(mode.split('_')[1]); cz = mm/1000
        g, kw = 'ik', dict(f=rng.uniform(2.2, 4.4), stride=rng.uniform(50, 110), lift=rng.uniform(6, 16), u0=rng.uniform(-26, 2), v0=rng.uniform(125, 134) - mm, duty=rng.uniform(0.5, 0.6))
    r = trial(g, casters='down', caster_z=cz, mu_ball=(float(mode.split('_')[2]) if mode.startswith('pounce') else None), **kw)
    if r and r['tilt'] < 8 and abs(r['v1'] - r['v2']) < 0.15*abs(r['v']) and r['zpp'] < (0.03 if mode.startswith('pounce') else 0.015): res.append((float(r['v']), kw, {k: float(x) for k, x in r.items()}))
    res.sort(key=lambda x: -x[0]); json.dump(res, open(f'out/sweep9_{mode}_{seed}.json', 'w'))

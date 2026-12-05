from sweep3 import *
import sys
mode = sys.argv[1]; seed = int(sys.argv[2]); n = int(sys.argv[3]); rng = np.random.default_rng(seed); res = []
def vc(mm): return 135.5 - mm/0.966          # leg-plane depth at which the foot just touches the floor with the casters pinned mm above fully down
for i in range(n):
    mm = float(rng.choice([0, 8, 15, 22]))
    if mode == 'ik':
        g, mu = 'ik', None
        kw = dict(f=rng.uniform(2.0, 4.4), stride=rng.uniform(30, 105), lift=rng.uniform(6, 16), u0=rng.uniform(-24, 2), v0=vc(mm) + rng.uniform(-1.5, 4), duty=rng.uniform(0.5, 0.6))
    else:                                    # pounce_<pattern>
        g, mu = 'pounce', None; pat = mode.split('_')[1]
        kw = dict(f=rng.uniform(0.9, 3.0), stride=rng.uniform(30, 100), u0=rng.uniform(-26, 2), v_top=vc(mm) + rng.uniform(-1, 2), press=rng.uniform(0, 8), lift=rng.uniform(8, 18), hold=rng.uniform(3, 8),
                  push=rng.uniform(0.08, 0.35), ret=rng.uniform(0.12, 0.35), pattern=pat)
    r = trial(g, casters='down', caster_z=mm/1000, mu_ball=mu, **kw)
    if r and r['tilt'] < 8 and abs(r['v1'] - r['v2']) < 0.15*abs(r['v']) and r['zpp'] < 0.03: res.append((float(r['v']), dict(kw, caster_mm=mm), {k: float(x) for k, x in r.items()}))
    res.sort(key=lambda x: -x[0]); json.dump(res, open(f'out/sweep10_{mode}_{seed}.json', 'w'))

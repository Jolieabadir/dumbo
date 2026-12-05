from sweep3 import *
import sys
cast = sys.argv[1]; seed = int(sys.argv[2]); rng = np.random.default_rng(seed); res = []
for i in range(48):
    kw = dict(f=rng.uniform(1.8, 3.4), A=rng.uniform(7, 14), B=rng.uniform(6, 20), beta0=rng.uniform(14, 30) if cast == 'down' else rng.uniform(18, 32), alpha0=rng.uniform(0, 6))
    r = trial(casters=cast, **kw)
    if r and r['tilt'] < 8 and abs(r['v1'] - r['v2']) < 0.15*abs(r['v']) and r['zpp'] < 0.012: res.append((float(r['v']), kw, {k: float(x) for k, x in r.items()}))
    res.sort(key=lambda x: -x[0]); json.dump(res, open(f'out/sweep7_{cast}_{seed}.json', 'w'))

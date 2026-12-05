from sweep3 import *
import sys
seed = int(sys.argv[1]); rng = np.random.default_rng(seed); res = []
for i in range(40):
    kw = dict(f=rng.uniform(1.8, 3.4), stride=rng.uniform(40, 80), lift=rng.uniform(7, 18), u0=rng.uniform(-18, 0), v0=rng.uniform(122, 130), duty=rng.uniform(0.5, 0.6))
    r = trial('ik', **kw)
    if r and r['tilt'] < 8 and abs(r['v1'] - r['v2']) < 0.15*abs(r['v']) and r['zpp'] < 0.012: res.append((float(r['v']), kw, {k: float(x) for k, x in r.items()}))
res.sort(key=lambda x: -x[0]); json.dump(res, open(f'out/sweep6_{seed}.json', 'w'))

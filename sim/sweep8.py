from sweep3 import *
import sys
mode = sys.argv[1]; seed = int(sys.argv[2]); n = int(sys.argv[3]); rng = np.random.default_rng(seed); res = []
B_DOWN = dict(f=3.24, A=10.62, B=14.9, beta0=23.53, alpha0=3.97)
def sample():
    if mode == 'none':   return 'sine', 'none', None, dict(f=rng.uniform(1.8, 3.6), A=rng.uniform(7, 14), B=rng.uniform(6, 20), beta0=rng.uniform(18, 34), alpha0=rng.uniform(-2, 6))
    if mode == 'down':                                   # half wide, half local around the current best
        if rng.random() < 0.5: return 'sine', 'down', None, dict(f=rng.uniform(2.8, 4.4), A=rng.uniform(8, 15), B=rng.uniform(6, 22), beta0=rng.uniform(18, 30), alpha0=rng.uniform(0, 7))
        return 'sine', 'down', None, {k: v*(1 + rng.normal(0, 0.07)) for k, v in B_DOWN.items()}
    if mode == 'tri':                                    # trot with a constant-speed stance sweep (no glide), casters down
        pu = rng.uniform(0.35, 0.55)
        return 'coast', 'down', None, dict(f=rng.uniform(2.5, 6.0), A=rng.uniform(7, 13), alpha0=rng.uniform(-2, 4), beta_push=rng.uniform(21, 27), lift=rng.uniform(8, 22), push=pu, ret=0.92 - pu, pattern='trot')
    if mode.startswith('bound'):
        c = mode.split('_')[1]
        return 'sine', c, None, dict(pattern='bound', f=rng.uniform(1.5, 4.0), A=rng.uniform(5, 14), B=rng.uniform(6, 22), beta0=rng.uniform(18, 32) , alpha0=rng.uniform(-2, 6))
    mu = float(mode.split('_')[1])                       # coast_<mu>
    return 'coast', 'down', mu, dict(f=rng.uniform(0.8, 3.0), A=rng.uniform(6, 14), alpha0=rng.uniform(-6, 3), beta_push=rng.uniform(18, 27), lift=rng.uniform(12, 30),
                                     push=rng.uniform(0.12, 0.4), ret=rng.uniform(0.15, 0.4), pattern=str(rng.choice(['sync', 'trot'])))
for i in range(n):
    g, c, mu, kw = sample()
    r = trial(g, casters=c, mu_ball=mu, **kw)
    if r and r['tilt'] < 8 and abs(r['v1'] - r['v2']) < 0.15*abs(r['v']) and r['zpp'] < 0.015: res.append((float(r['v']), kw, {k: float(x) for k, x in r.items()}))
    res.sort(key=lambda x: -x[0]); json.dump(res, open(f'out/sweep8_{mode}_{seed}.json', 'w'))

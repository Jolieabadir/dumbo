from sweep3 import *
import sys
T = {'a': [('sine', 'down', None, dict(f=3.29, A=11.12, B=14.97, beta0=24.01, alpha0=4.15)),
           ('coast', 'down', None, dict(f=2.95, A=13.15, alpha0=-0.9, beta_push=24.52, lift=16.99, push=0.32, ret=0.26, pattern='trot')),
           ('sine', 'down', None, dict(pattern='bound', f=3.9, A=10.87, B=12.85, beta0=20.03, alpha0=-1.2)),
           ('coast', 'down', 0.05, dict(f=2.76, A=7.33, alpha0=0.47, beta_push=25.15, lift=13.56, push=0.24, ret=0.16, pattern='sync'))],
     'b': [('coast', 'down', None, dict(f=3.55, A=12.67, alpha0=-0.65, beta_push=21.12, lift=8.93, push=0.5, ret=0.42, pattern='trot')),
           ('coast', 'down', None, dict(f=2.82, A=12.95, alpha0=-0.94, beta_push=21.07, lift=17.25, push=0.16, ret=0.33, pattern='sync')),
           ('coast', 'down', None, dict(f=2.76, A=7.33, alpha0=0.47, beta_push=25.15, lift=13.56, push=0.24, ret=0.16, pattern='sync')),
           ('coast', 'down', 0.05, dict(f=2.95, A=13.15, alpha0=-0.9, beta_push=24.52, lift=16.99, push=0.32, ret=0.26, pattern='trot'))]}
for g, c, mu, kw in T[sys.argv[1]]:
    r = trial(g, casters=c, mu_ball=mu, **kw); print(g, mu, kw, None if r is None else {k: round(float(x), 3) for k, x in r.items()}, flush=True)

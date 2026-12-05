from sweep3 import *
import sys
tests = {
 'a': [('down', dict(f=3.17, A=11.68, B=8.71, beta0=25.78, alpha0=3.71)), ('down', dict(f=3.24, A=10.62, B=14.9, beta0=23.53, alpha0=3.97)), ('down', dict(f=3.6, A=11.68, B=8.71, beta0=25.78, alpha0=3.71)), ('down', dict(f=4.0, A=11.0, B=9.0, beta0=25.8, alpha0=3.7))],
 'b': [('up', dict(f=2.19, A=12.92, B=16.39, beta0=25.64, alpha0=3.97)), ('up', dict(f=2.53, A=11.39, B=11.99, beta0=26.79, alpha0=5.19)), ('down', dict(f=3.6, A=10.0, B=9.0, beta0=25.8, alpha0=3.7)), ('down', dict(f=3.4, A=12.5, B=8.5, beta0=26.5, alpha0=2.5))],
 'c': [('none', dict(f=2.19, A=12.92, B=16.39, beta0=25.64, alpha0=3.97)), ('none', dict(f=2.38, A=10.33, B=12.55, beta0=29.75, alpha0=3.72)), ('none', dict(f=2.53, A=11.39, B=11.99, beta0=26.79, alpha0=5.19)), ('up', dict(f=2.38, A=10.33, B=12.55, beta0=29.75, alpha0=3.72))]}
for c, kw in tests[sys.argv[1]]:
    r = trial(casters=c, **kw); print(c, kw, None if r is None else {k: round(float(x), 3) for k, x in r.items()}, flush=True)

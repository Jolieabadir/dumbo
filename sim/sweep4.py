from sweep3 import *
import itertools
def best(label, gait, grid, casters='up', tiltmax=12, **fixed):
    out = []
    keys = list(grid)
    for vals in itertools.product(*grid.values()):
        kw = dict(fixed, **dict(zip(keys, vals)))
        r = trial(gait, T=8.0, casters=casters, **kw)
        if r: out.append((r['v'], kw, r))
    out.sort(key=lambda x: -x[0])
    ok = [o for o in out if o[2]['tilt'] < tiltmax]
    print(label, len(out), 'ran')
    for v, kw, r in (ok or out)[:3]: print('   ', round(v, 3), kw, {k: round(float(x), 3) for k, x in r.items()})
    return (ok or out)[0] if out else None
R = {}
R['crawl'] = best('crawl ik', 'ik', dict(f=[0.6, 0.9, 1.2, 1.6], stride=[40, 55, 70], lift=[10, 16]), pattern='crawl', duty=0.75, u0=-12.0, v0=126.0)
R['bound'] = best('bound', 'sine', dict(f=[1.5, 2.2, 3.0], A=[5, 8, 11], B=[8, 14], beta0=[22, 30]), pattern='bound', alpha0=3.0, tiltmax=15)
R['pace'] = best('pace', 'sine', dict(f=[1.5, 2.2, 3.0], A=[5, 8, 11], B=[8, 14], beta0=[22, 30]), pattern='pace', alpha0=3.0, tiltmax=15)
R['hybrid'] = best('hybrid', 'sine', dict(f=[1.5, 2.2, 3.0], A=[8, 11], B=[10, 18], beta0=[14, 18, 22], alpha0=[2.0, 6.0]), casters='down')
json.dump({k: (v[0], v[1], v[2]) if v else None for k, v in R.items()}, open('out/sweep4.json', 'w'), default=float, indent=1)

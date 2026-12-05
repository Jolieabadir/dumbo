import itertools, sys, json
from dumbo_sim import *
def trial(gait, T=5.0, env='flat', casters='up', **kw):
    d = Dumbo(env=env, casters=casters)
    try:
        log = d.run(gait, T, **kw)
    except ValueError as e:
        d.close(); return None
    vx, vy, v = speed_of(log); rp = np.array([r['rpy'] for r in log]); zmin = min(r['com'][2] for r in log)
    tau = max(abs(r[t][k]) for r in log for t in ('FL','FR','RL','RR') for k in ('hip_tau','crank_tau'))
    d.close(); return vx, vy, np.degrees(np.abs(rp[:, :2]).max()), zmin, tau
if __name__ == '__main__':
    res = []
    for f, A, B, b0, a0 in itertools.product([1.5, 2.5, 3.5], [8, 14, 20], [12, 22], [20, 30], [-8, 0]):
        r = trial('sine', f=f, A=A, B=B, beta0=b0, alpha0=a0)
        if r: res.append((r[0], f, A, B, b0, a0, r[1], r[2], r[3], r[4]))
    res.sort(reverse=True)
    for r in res[:15]: print(' '.join(f'{x:7.3f}' for x in r))
    print('...'); 
    for r in res[-3:]: print(' '.join(f'{x:7.3f}' for x in r))

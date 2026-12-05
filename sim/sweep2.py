from sweep import *
rng = np.random.default_rng(0); res = []
for i in range(140):
    kw = dict(f=rng.uniform(1.8, 4.0), A=rng.uniform(5, 16), B=rng.uniform(6, 20), beta0=rng.uniform(14, 34), alpha0=rng.uniform(-6, 6))
    r = trial('sine', **kw)
    if r and r[2] < 12: res.append((r[0], kw, r))
res.sort(key=lambda x: -x[0])
for v, kw, r in res[:12]: print(round(v, 3), {k: round(x, 1) for k, x in kw.items()}, [round(float(x), 3) for x in r[1:]])
print(len(res), 'valid')
json.dump([(v, kw) for v, kw, r in res[:12]], open('out/sweep2.json', 'w'))

import tricks as T, dumbo_sim as S, numpy as np, imageio, json
from PIL import Image, ImageDraw, ImageFont
font = ImageFont.truetype('/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf', 20)
SPIN_DOWN = dict(f=3.38, A=12.47, B=19.17, beta0=18.87, alpha0=3.02, pattern='bound')
SPIN_NONE = dict(f=1.52, A=7.86, B=10.33, beta0=26.79, alpha0=3.89, pattern='bound')
PLAN = [('Spin on the casters', 'spin', 'down', 6.0, SPIN_DOWN, (640, 360, 35, -35, 1.0)),
        ('Sit (casters off)', 'sit', 'none', 4.0, {}, (640, 360, 60, -12, 0.8)),
        ('Bow (casters off)', 'bow', 'none', 3.6, {}, (640, 360, 60, -12, 0.8)),
        ('Push-ups (casters off)', 'pushups', 'none', 4.3, {}, (640, 360, 60, -12, 0.8)),
        ('Lie down and get up (casters off)', 'liedown', 'none', 4.6, {}, (640, 360, 60, -12, 0.8)),
        ('Wiggle (casters off)', 'wiggle', 'none', 4.5, {}, (640, 360, 5, -12, 0.8)),
        ('Rock (casters off)', 'nod', 'none', 4.5, {}, (640, 360, 80, -12, 0.8)),
        ('Wave (casters off)', 'wave', 'none', 5.0, {}, (640, 360, 20, -12, 0.75)),
        ('Tippy taps (casters off)', 'taps', 'none', 3.5, dict(f=2.5, B=14), (640, 360, 40, -14, 0.9)),
        ('Turn in place (casters off)', 'spin', 'none', 6.0, SPIN_NONE, (640, 360, 35, -35, 1.0))]
out = []; res = []; strips = {}
for label, name, cast, dur, kw, cam in PLAN:
    fr = []; r = T.trial(name, T=dur, casters=cast, frames=fr, cam=cam, **kw); r['label'] = label; res.append(r); print(label, {k: round(v, 1) for k, v in r.items() if isinstance(v, float)})
    strips[name + '_' + cast] = fr
    for f_ in fr:
        im = Image.fromarray(f_); ImageDraw.Draw(im).text((12, 10), label, fill=(25, 25, 25), font=font); out.append(np.array(im))
imageio.mimsave('out/tricks.mp4', out, fps=30, quality=7, macro_block_size=None)
json.dump(res, open('out/tricks.json', 'w'), indent=1)
W = Image.new('RGB', (640*3, 360*2), 'white')
for i, (k, idx) in enumerate([('sit_none', 60), ('bow_none', 55), ('pushups_none', 24), ('liedown_none', 70), ('wave_none', 55), ('wave_none', 62)]):
    W.paste(Image.fromarray(strips[k][idx]), ((i % 3)*640, (i//3)*360))
W.resize((1440, 540)).save('out/tricks_check.png')

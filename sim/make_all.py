"""Runs every experiment for the Step 7 deck and writes figures, videos and results.json to out/."""
import imageio, json, sys, math
import matplotlib; matplotlib.use('Agg'); import matplotlib.pyplot as plt
from PIL import Image, ImageDraw, ImageFont
from dumbo_sim import *
OUT = os.path.join(HERE, 'out'); os.makedirs(OUT, exist_ok=True)
C = ['#257de0', '#f47230', '#00b894', '#f2a600']; INK, SUB, GRID = '#191919', '#666666', '#e6e6e6'
plt.rcParams.update({'font.family': 'DejaVu Sans', 'font.size': 11, 'axes.edgecolor': '#bbbbbb', 'axes.labelcolor': SUB, 'xtick.color': SUB, 'ytick.color': SUB,
                     'axes.spines.top': False, 'axes.spines.right': False, 'axes.grid': True, 'grid.color': GRID, 'grid.linewidth': 0.8, 'lines.linewidth': 2,
                     'axes.titlesize': 12, 'axes.titlecolor': INK, 'axes.titleweight': 'bold', 'axes.titlelocation': 'left', 'figure.dpi': 150, 'legend.frameon': False})
FAST = dict(f=2.19, A=12.92, B=16.39, beta0=25.64, alpha0=3.97)
RES = {}
TROT = json.load(open(os.path.join(HERE, 'out', 'best.json')))      # fastest stable sinusoidal trot per caster configuration (sweep7.py): {'down'|'up'|'none': {'kw':…, 'v':…}}
BEST_CAST = max(TROT, key=lambda c: TROT[c]['v']) if 'force' not in TROT else TROT['force']
TROT.pop('force', None)
FAST = TROT['up']['kw']
BEST = ('sine', TROT[BEST_CAST]['kw'])
TRI = dict(f=3.55, A=12.67, alpha0=-0.65, beta_push=21.12, lift=8.93, push=0.5, ret=0.42, pattern='trot')
COAST_PAIRS = dict(f=2.95, A=13.15, alpha0=-0.9, beta_push=24.52, lift=16.99, push=0.32, ret=0.26, pattern='trot')
COAST_SYNC = dict(f=2.76, A=7.33, alpha0=0.47, beta_push=25.15, lift=13.56, push=0.24, ret=0.16, pattern='sync')
BOUND_DOWN = dict(pattern='bound', f=3.9, A=10.87, B=12.85, beta0=20.03, alpha0=-1.2)

def video(name, gait, T, env='flat', casters='up', shell=True, yaw=35, pitch=-16, dist=0.62, fps=30, **kw):
    d = Dumbo(env=env, casters=casters, shell=shell); frames = []
    log = d.run(gait, T, frame_cb=lambda dd: frames.append(dd.render(yaw=yaw, pitch=pitch, dist=dist)), fps=fps, **kw)
    imageio.mimsave(f'{OUT}/{name}.mp4', frames, fps=fps, quality=8, macro_block_size=None)
    d.close(); return log, frames

def strip(frames, idx, name, cols=4, labels=None, w=480):
    ims = [Image.fromarray(frames[i]).resize((w, int(w*frames[i].shape[0]/frames[i].shape[1]))) for i in idx]
    rows = math.ceil(len(ims)/cols); h = ims[0].size[1]; S = Image.new('RGB', (cols*w, rows*h), 'white'); dr = ImageDraw.Draw(S)
    font = ImageFont.truetype('/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf', 20)
    for k, im in enumerate(ims):
        S.paste(im, ((k % cols)*w, (k//cols)*h))
        if labels: dr.text(((k % cols)*w + 10, (k//cols)*h + 8), labels[k], fill=(25, 25, 25), font=font)
    S.save(f'{OUT}/{name}.png')

# ------------------------------------------------------------------ 1. screenshots
def screenshots():
    for shell in (True, False):
        d = Dumbo(shell=shell)
        for _ in range(300): d.step(record=False)
        for nm, (yaw, pitch, dist) in dict(iso=(45, -18, 0.68), side=(0, -4, 0.75), front=(90, -4, 0.75), top=(0, -89, 0.8), rear=(215, -20, 0.75)).items():
            imageio.imwrite(f'{OUT}/shot_{"shell" if shell else "skel"}_{nm}.png', d.render(1280, 720, yaw, pitch, dist))
        if shell: imageio.imwrite(f'{OUT}/title.png', d.render(1600, 900, 50, -14, 0.6))
        d.close()
    for cast in ('down', 'none'):
        d = Dumbo(shell=False, casters=cast)
        for _ in range(300): d.step(record=False)
        imageio.imwrite(f'{OUT}/shot_cast_{cast}.png', d.render(1280, 720, 45, -18, 0.68)); d.close()

# ------------------------------------------------------------------ 2. fastest sinusoidal trot: video, frames, centroid, speed, motor plots
def fastest():
    T = 10.0
    G, GK = BEST
    log, frames = video('trot_fast', G, T, casters=BEST_CAST, **GK)
    _, fside = video('trot_fast_side', G, 5.0, casters=BEST_CAST, shell=False, yaw=0, pitch=-6, dist=0.6, **GK)
    f = GK['f']; i0 = int(3.0*30); per = 30/f
    idx = [int(round(i0 + per*k/8)) for k in range(8)]
    strip(fside, idx, 'frames_trot', labels=[f't = {i/30:.2f} s' for i in idx])
    strip(frames, idx, 'frames_trot_shell', labels=[f't = {i/30:.2f} s' for i in idx])
    t = np.array([r['t'] for r in log]); com = np.array([r['com'] for r in log])
    t0, t1 = 2.0, T; m = (t >= t0) & (t <= t1)
    x0, x1 = com[m][0], com[m][-1]; dx, dy = x1[0] - x0[0], x1[1] - x0[1]; dt = t[m][-1] - t[m][0]
    fit = np.polyfit(t[m], com[m][:, 0], 1)
    RES['fast'] = dict(gait=G, casters=BEST_CAST, params=GK, t0=float(t[m][0]), t1=float(t[m][-1]), x0=float(x0[0]), x1=float(x1[0]), y0=float(x0[1]), y1=float(x1[1]), dx=float(dx), dy=float(dy), dt=float(dt),
                       v_x=float(dx/dt), v_path=float(math.hypot(dx, dy)/dt), v_fit=float(fit[0]), z_mean=float(com[m][:, 2].mean()), z_pp=float(np.ptp(com[m][:, 2])),
                       roll_max=float(np.degrees(np.abs([r['rpy'][0] for r in log]).max())), pitch_max=float(np.degrees(np.abs([r['rpy'][1] for r in log]).max())),
                       body_len=0.29, stride_per_cycle=float(dx/dt/f))
    fig, ax = plt.subplots(1, 3, figsize=(14, 3.3), gridspec_kw=dict(width_ratios=[1.3, 1, 1]))
    ax[0].plot(t, com[:, 0], color=C[0]); ax[0].plot(t[m], np.polyval(fit, t[m]), color=INK, lw=1, ls='--')
    ax[0].scatter([t[m][0], t[m][-1]], [x0[0], x1[0]], color=INK, zorder=3, s=30)
    ax[0].annotate(f'({t[m][0]:.2f} s, {x0[0]:.3f} m)', (t[m][0], x0[0]), textcoords='offset points', xytext=(8, -14), color=INK, fontsize=9)
    ax[0].annotate(f'({t[m][-1]:.2f} s, {x1[0]:.3f} m)', (t[m][-1], x1[0]), textcoords='offset points', xytext=(-128, 2), color=INK, fontsize=9)
    ax[0].set(title='Centroid forward position x(t)', xlabel='time (s)', ylabel='x (m)')
    ax[1].plot(com[:, 0], com[:, 1]*1000, color=C[0]); ax[1].set(title='Centroid path, top view', xlabel='x (m)', ylabel='y (mm)')
    ax[2].plot(t, com[:, 2]*1000, color=C[0]); ax[2].set(title='Centroid height z(t)', xlabel='time (s)', ylabel='z (mm)')
    fig.tight_layout(); fig.savefig(f'{OUT}/centroid.png'); plt.close(fig)
    # motor plots: FL + FR, 2 s window
    w = (t >= 3.0) & (t <= 3.0 + 3/f); tt = t[w]
    def col(tag, k):
        if k == 'crank_w': return np.radians(np.gradient(np.convolve(np.array([r[tag]['crank_deg'] for r in log]), np.ones(9)/9, 'same'), DT))[w]
        return np.array([r[tag][k] for r in log])[w]
    fig, ax = plt.subplots(2, 3, figsize=(16.6, 6.0), sharex=True)
    for j, (servo, ka, kw_, kt, kc) in enumerate((('Hip servo', 'hip_deg', 'hip_w', 'hip_tau', 'cmd_hip'), ('Crank (knee) servo', 'crank_deg', 'crank_w', 'crank_tau', None))):
        for n, tag in enumerate(('FL', 'FR', 'RL', 'RR')):
            ax[j, 0].plot(tt, col(tag, ka), color=C[n], label=tag)
            ax[j, 1].plot(tt, np.degrees(col(tag, kw_)), color=C[n], label=tag)
            ax[j, 2].plot(tt, col(tag, kt), color=C[n], label=tag)
        ax[j, 0].set(title=f'{servo}: angle from CAD rest', ylabel='angle (deg)'); ax[j, 1].set(title=f'{servo}: speed', ylabel='speed (deg/s)')
        ax[j, 2].set(title=f'{servo}: torque', ylabel='torque (N m)')
        ax[j, 2].axhline(TAU_SERVO, color=SUB, lw=1, ls=':'); ax[j, 2].axhline(-TAU_SERVO, color=SUB, lw=1, ls=':')
        ax[j, 2].annotate('servo limit ±2.8 N m', (tt[-1], TAU_SERVO), textcoords='offset points', xytext=(-110, -11), color=SUB, fontsize=8)
        ax[j, 1].axhline(332, color=SUB, lw=1, ls=':'); ax[j, 1].axhline(-332, color=SUB, lw=1, ls=':'); ax[j, 1].annotate('no-load speed ±332 deg/s', (tt[-1], 332), textcoords='offset points', xytext=(-135, -11), color=SUB, fontsize=8)
    ax[0, 1].legend(ncol=4, loc='upper center', bbox_to_anchor=(0.5, 1.3), fontsize=10)
    for a_ in ax[1]: a_.set_xlabel('time (s)')
    fig.tight_layout(); fig.savefig(f'{OUT}/motors.png'); plt.close(fig)
    allv = lambda k: np.array([[r[tg][k] for tg in ('FL', 'FR', 'RL', 'RR')] for r in log])[m]
    RES['fast'].update(hip_tau_rms=float(np.sqrt((allv('hip_tau')**2).mean())), hip_tau_peak=float(np.abs(allv('hip_tau')).max()),
                       crank_tau_rms=float(np.sqrt((allv('crank_tau')**2).mean())), crank_tau_peak=float(np.abs(allv('crank_tau')).max()),
                       hip_w_peak=float(np.degrees(np.abs(allv('hip_w')).max())),
                       crank_w_peak=float(max(np.abs(np.gradient(np.convolve(np.array([r[tg]['crank_deg'] for r in log]), np.ones(9)/9, 'same'), DT))[m][20:-20].max() for tg in ('FL', 'FR', 'RL', 'RR'))))

def sine_run():
    log, frames = video('trot_sine', 'sine', 10.0, **FAST)
    t = np.array([r['t'] for r in log]); com = np.array([r['com'] for r in log]); m = t >= 2.0
    RES['sine'] = dict(params=FAST, t0=float(t[m][0]), t1=float(t[m][-1]), x0=float(com[m][0, 0]), x1=float(com[m][-1, 0]), v_x=float((com[m][-1, 0] - com[m][0, 0])/(t[m][-1] - t[m][0])),
                       dy=float(com[m][-1, 1] - com[m][0, 1]), tilt=float(np.degrees(np.abs([r['rpy'][:2] for r in log]).max())))
    f = FAST['f']; idx = [int(round(90 + 30/f*k/4)) for k in range(4)]
    strip(frames, idx, 'frames_sine', cols=2, labels=[f't = {i/30:.2f} s' for i in idx], w=640)

# ------------------------------------------------------------------ 3. forward kinematics check against PyBullet
def fk_check():
    d = Dumbo(shell=False); rows = []
    for a, b in ((15, 29), (0, 22), (-10, 30), (8, 40), (-15, 55)):
        d.set_pose({tag: (a, b) for *_, tag in LEGS}, reset=True)
        p.resetBasePositionAndOrientation(d.rob, [0, 0, 0.3], [0, 0, 0, 1])
        bp, bo = p.getBasePositionAndOrientation(d.rob); com_l = np.array(p.getDynamicsInfo(d.rob, -1)[3])
        org = np.array(bp) - com_l                                     # base link frame origin in world (no rotation)
        for fx, fy, tag in LEGS:
            ls = p.getLinkState(d.rob, d.j[f'knee_{tag}'], computeForwardKinematics=1); kpos = np.array(ls[4]); R = np.array(p.getMatrixFromQuaternion(ls[5])).reshape(3, 3)
            H, e_f, e_o, e_d = K.leg_frame(fx, fy)
            F0 = (H + e_f*K.fk_plane(K.ALPHA0, K.BETA0)[1][0] + e_d*K.fk_plane(K.ALPHA0, K.BETA0)[1][1] + e_o*K.FOOT_O)/1000
            K0 = (H + e_f*K.fk_plane(K.ALPHA0, K.BETA0)[0][0] + e_d*K.fk_plane(K.ALPHA0, K.BETA0)[0][1])/1000
            hipw = np.array(p.getLinkState(d.rob, d.j[f'hip_{tag}'], computeForwardKinematics=1)[4])
            sim = kpos + R @ (F0 - K0) - hipw + H/1000                # ankle point carried by the shank link, base coords
            mine = K.fk(fx, fy, a, b)/1000
            rows.append((a, b, tag, (mine*1000).round(2).tolist(), (sim*1000).round(2).tolist(), float(np.linalg.norm(mine - sim)*1000)))
    d.close(); RES['fk'] = rows; print('FK max error mm', max(r[-1] for r in rows))
    # figure: leg in its plane for three poses
    fig, ax = plt.subplots(figsize=(7.0, 3.6))
    for n, (a, b) in enumerate(((15, 29), (0, 22), (-12, 45))):
        Kp, Fp = K.fk_plane(a, b); r = K.crank_for(a, b)
        ax.plot([0, Kp[0], Fp[0]], [0, Kp[1], Fp[1]], color=C[n], marker='o', ms=6, label=f'α = {a}°, β = {b}°\nfoot ({Fp[0]:.1f}, {Fp[1]:.1f}) mm')
        ax.plot([K.C[0], r[1][0], r[2][0]], [K.C[1], r[1][1], r[2][1]], color=C[n], lw=1.2, ls='--', marker='.', ms=6)
    ax.scatter([0, K.C[0]], [0, K.C[1]], color=INK, zorder=4, s=30); ax.annotate('hip H', (0, 0), xytext=(6, -4), textcoords='offset points', fontsize=9); ax.annotate('crank axis C', (K.C[0], K.C[1]), xytext=(-78, -4), textcoords='offset points', fontsize=9)
    ax.invert_yaxis(); ax.set_aspect('equal'); ax.set(xlabel='u, forward (mm)', ylabel='v, down (mm)', title='Leg plane (crank and pushrod dashed)')
    ax.legend(loc='center left', bbox_to_anchor=(1.02, 0.5), fontsize=9); fig.tight_layout(); fig.savefig(f'{OUT}/fk.png'); plt.close(fig)

# ------------------------------------------------------------------ 4. IK gait
def ik_run():
    kw = dict(f=2.35, stride=67.0, lift=10.5, u0=-3.2, v0=124.8, duty=0.52)      # robust fast set from an 80-trial random search (sweep6.py)
    log, frames = video('trot_ik', 'ik', 10.0, **kw)
    RES['ik'] = dict(params=kw, v_x=speed_of(log, 2.0)[0], tilt=float(np.degrees(np.abs([r['rpy'][:2] for r in log]).max())))
    # planned foot path vs path actually followed (from measured joint angles through FK)
    ph = np.linspace(0, 1, 200); plan = []
    for s in ph:
        a, b = ik_gait(s/kw['f'], **kw)['FL']; plan.append(K.fk_plane(a, b)[1])
    plan = np.array(plan)
    act = np.array([K.fk_plane(K.ALPHA0 - r['FL']['hip_deg'], r['FL']['knee_deg'])[1] for r in log if r['t'] > 3.0])
    ab = np.array([ik_gait(s/kw['f'], **kw)['FL'] for s in ph])
    fig, ax = plt.subplots(2, 1, figsize=(7.6, 5.6), gridspec_kw=dict(height_ratios=[1, 1.5]))
    ax[0].plot(act[:, 0], act[:, 1], color=C[1], lw=1.2, label='followed (measured joints → FK)'); ax[0].plot(plan[:, 0], plan[:, 1], color=C[0], label='planned foot path')
    ax[0].invert_yaxis(); ax[0].set_aspect('equal'); ax[0].set(title='FL foot path in the leg plane', xlabel='u, forward (mm)', ylabel='v, down (mm)'); ax[0].legend(fontsize=9, loc='center left', bbox_to_anchor=(1.02, 0.5))
    ax[1].plot(ph, ab[:, 0], color=C[0], label='α thigh angle'); ax[1].plot(ph, ab[:, 1], color=C[1], label='β knee bend')
    ax[1].set(title='IK output over one gait cycle', xlabel='gait phase', ylabel='angle (deg)'); ax[1].legend(fontsize=9)
    fig.tight_layout(); fig.savefig(f'{OUT}/ik.png'); plt.close(fig)

# ------------------------------------------------------------------ 5. other locomotion patterns
def patterns():
    tests = [('Trot, casters down (hybrid)', 'sine', dict(TROT['down']['kw']), 'down'),
             ('Trot, casters raised', 'sine', dict(TROT['up']['kw']), 'up'),
             ('Trot, casters removed', 'sine', dict(TROT['none']['kw']), 'none'),
             ('Trot, constant-speed stance, casters down', 'coast', dict(TRI), 'down'),
             ('Push and glide, diagonal pairs, casters down', 'coast', dict(COAST_PAIRS), 'down'),
             ('Push and glide, all four together, casters down', 'coast', dict(COAST_SYNC), 'down'),
             ('Trot planned with IK, casters raised', 'ik', dict(RES['ik']['params']), 'up'),
             ('Crawl, casters raised', 'ik', dict(f=1.6, stride=70.0, lift=10.0, u0=-12.0, v0=126.0, pattern='crawl', duty=0.75), 'up'),
             ('Bound, casters down', 'sine', dict(BOUND_DOWN), 'down'),
             ('Bound, casters raised', 'sine', dict(f=3.0, A=5.0, B=8.0, beta0=30.0, alpha0=3.0, pattern='bound'), 'up'),
             ('Pace, casters raised', 'sine', dict(f=2.2, A=5.0, B=14.0, beta0=30.0, alpha0=3.0, pattern='pace'), 'up')]
    rows = []; clips = []
    for name, g, kw, cast in tests:
        T = 10.0
        try:
            d = Dumbo(casters=cast); fr = []
            log = d.run(g, T, frame_cb=lambda dd: fr.append(dd.render(640, 360, 35, -16, 0.8)), fps=30, **kw); d.close()
        except ValueError as e: print('skip', name, e); d.close(); continue
        v = speed_of(log, 2.0); rp = np.degrees(np.abs([r['rpy'][:2] for r in log]).max())
        rows.append(dict(name=name, v_x=v[0], v_y=v[1], tilt=float(rp), casters=cast, params=kw)); clips.append((name, fr[-90:]))
        print(name, round(v[0], 3), round(float(rp), 1))
    RES['patterns'] = rows
    font = ImageFont.truetype('/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf', 20); out = []
    for name, fr in clips:
        for f_ in fr:
            im = Image.fromarray(f_); ImageDraw.Draw(im).text((12, 10), name, fill=(25, 25, 25), font=font); out.append(np.array(im))
    imageio.mimsave(f'{OUT}/patterns.mp4', out, fps=30, quality=8, macro_block_size=None)
    strip([c[1][60] for c in clips], range(len(clips)), 'frames_patterns', cols=4, labels=[c[0].split(' (')[0].replace(', casters', ',').replace('Push and glide', 'Glide').replace('constant-speed stance', 'const. stance') for c in clips], w=480)

# ------------------------------------------------------------------ 5b. push and glide on the casters, and how much the ball friction matters
def coast_study():
    rows = []; logs = {}
    for name, g, kw in (('Sinusoidal trot (continuous push)', 'sine', TROT['down']['kw']), ('Push and glide, diagonal pairs', 'coast', COAST_PAIRS), ('Push and glide, all four together', 'coast', COAST_SYNC)):
        r = dict(name=name)
        for mu in (0.2, 0.1, 0.05):
            d = Dumbo(casters='down', mu_ball=mu); d.light = True; log = d.run(g, 10.0, **kw); d.close()
            r[f'v_{mu}'] = speed_of(log, 2.0)[0]; logs[(name, mu)] = log
        rows.append(r); print(r)
    RES['coast'] = rows
    fig, ax = plt.subplots(1, 2, figsize=(14, 3.6))
    for n, mu in enumerate((0.2, 0.05)):
        log = logs[('Push and glide, all four together', mu)]; t = np.array([r['t'] for r in log]); x = np.array([r['com'][0] for r in log])
        vx = np.gradient(np.convolve(x, np.ones(25)/25, 'same'), DT); w = (t >= 4.0) & (t <= 4.0 + 4/COAST_SYNC['f'])
        ax[0].plot(t[w], vx[w], color=C[n], label=f'ball friction {mu}'); ax[1].plot(t, x, color=C[n], label=f'ball friction {mu}')
    ax[0].axhline(0, color=SUB, lw=1); ax[0].set(title='All four together: forward speed over four cycles', xlabel='time (s)', ylabel='speed (m/s)'); ax[0].legend(fontsize=9)
    ax[1].set(title='All four together: distance covered', xlabel='time (s)', ylabel='x (m)'); ax[1].legend(fontsize=9)
    fig.tight_layout(); fig.savefig(f'{OUT}/coast.png'); plt.close(fig)
    out = []; font = ImageFont.truetype('/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf', 20)
    for name, kw, mu in (('Push and glide, all four together (ball friction 0.05)', COAST_SYNC, 0.05), ('Push and glide, diagonal pairs (ball friction 0.2)', COAST_PAIRS, 0.2)):
        d = Dumbo(casters='down', mu_ball=mu); fr = []; d.run('coast', 6.0, frame_cb=lambda dd: fr.append(dd.render(640, 360, 35, -16, 0.8)), **kw); d.close()
        for f_ in fr[30:]:
            im = Image.fromarray(f_); ImageDraw.Draw(im).text((12, 10), name, fill=(25, 25, 25), font=font); out.append(np.array(im))
    imageio.mimsave(f'{OUT}/coast.mp4', out, fps=30, quality=8, macro_block_size=None)

# ------------------------------------------------------------------ 6. other goals: jump, turn in place
def goals():
    d = Dumbo(); fr = []; log = d.run('jump', 2.2, frame_cb=lambda dd: fr.append(dd.render(640, 360, 20, -8, 0.75)), fps=60); d.close()
    z = np.array([r['com'][2] for r in log]); t = np.array([r['t'] for r in log]); zs = z[(t > 0.1) & (t < 0.3)].mean()
    RES['jump'] = dict(z_stand=float(zs), z_crouch=float(z[t < 1.0].min()), z_peak=float(z.max()), rise=float(z.max() - zs), t_peak=float(t[z.argmax()]))
    imageio.mimsave(f'{OUT}/jump.mp4', fr, fps=30, quality=8, macro_block_size=None)
    k = int(RES['jump']['t_peak']*60); strip(fr, [10, 55, 62, min(k, len(fr) - 1), min(k + 8, len(fr) - 1), len(fr) - 1], 'frames_jump', cols=3, w=640,
                                             labels=['stand', 'crouch', 'push', 'peak', 'landing', 'recovered'])
    fig, ax = plt.subplots(figsize=(6, 3.2)); ax.plot(t, z*1000, color=C[0]); ax.axhline(zs*1000, color=SUB, lw=1, ls=':')
    ax.set(title='Jump: centroid height', xlabel='time (s)', ylabel='z (mm)'); fig.tight_layout(); fig.savefig(f'{OUT}/jump.png'); plt.close(fig)
    # turning: steer the trot by shortening the left stride
    d = Dumbo(casters='down'); fr = []; log = d.run('sine', 6.0, frame_cb=lambda dd: fr.append(dd.render(640, 360, 35, -40, 1.2, follow=False, target=[0.3, 0.25, 0.05])), **dict(TROT['down']['kw'], A=7.0, turn=0.5)); d.close()
    yaw = np.unwrap([r['rpy'][2] for r in log]); t = np.array([r['t'] for r in log]); com = np.array([r['com'] for r in log])
    RES['turn'] = dict(yaw_rate_deg_s=float(np.degrees((yaw[-1] - yaw[t >= 2.0][0])/(t[-1] - 2.0))), v=float(speed_of(log, 2.0)[2]))
    imageio.mimsave(f'{OUT}/turn.mp4', fr, fps=30, quality=8, macro_block_size=None)
    fig, ax = plt.subplots(figsize=(4.6, 3.6)); ax.plot(com[:, 0], com[:, 1], color=C[0]); ax.set_aspect('equal'); ax.set(title='Steered trot, top view', xlabel='x (m)', ylabel='y (m)')
    fig.tight_layout(); fig.savefig(f'{OUT}/turn.png'); plt.close(fig)

# ------------------------------------------------------------------ 7. other environments
def envs():
    rows = []; clips = []
    for name, env, mu in (('Flat floor (reference)', 'flat', None), ('Obstacles: 14 ridges, 3–8 mm tall', 'bumps', None), ('5° uphill slope', 'slope', None), ('Wind: 1.8 N head/cross wind', 'wind', None), ('Slippery floor (μ = 0.3)', 'flat', 0.3)):
        d = Dumbo(env=env, mu_floor=mu, casters=BEST_CAST); fr = []
        log = d.run('sine', 8.0, frame_cb=lambda dd: fr.append(dd.render(640, 360, 35, -16, 0.85)), **BEST[1]); d.close()
        c0 = [r for r in log if r['t'] >= 2.0][0]['com']; c1 = log[-1]['com']; v = (c1 - c0)/6.0
        rp = np.degrees(np.abs([r['rpy'][:2] for r in log]).max())
        rows.append(dict(name=name, v_x=float(v[0]), v_y=float(v[1]), climb=float(c1[2] - c0[2]), tilt=float(rp))); clips.append((name, fr[60:210])); print(name, v.round(3), round(float(rp), 1))
    RES['envs'] = rows
    font = ImageFont.truetype('/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf', 20); out = []
    for name, fr in clips:
        for f_ in fr:
            im = Image.fromarray(f_); ImageDraw.Draw(im).text((12, 10), name, fill=(25, 25, 25), font=font); out.append(np.array(im))
    imageio.mimsave(f'{OUT}/environments.mp4', out, fps=30, quality=8, macro_block_size=None)
    strip([c[1][100] for c in clips[1:]], range(4), 'frames_envs', cols=2, labels=[c[0] for c in clips[1:]], w=640)

# ------------------------------------------------------------------ 8. one highlight picture per URDF link
def highlights():
    d = Dumbo(shell=False)
    for _ in range(200): d.step(record=False)
    vs = p.getVisualShapeData(d.rob); orig = {}
    for v in vs: orig.setdefault(v[1], []).append(v[7])
    names = {-1: 'base'}; names.update({i: p.getJointInfo(d.rob, i)[12].decode() for i in range(p.getNumJoints(d.rob))})
    views = dict(FL=(135, -14), FR=(45, -14), RL=(225, -14), RR=(-45, -14))
    for li, nm in names.items():
        for k in range(len(orig[li])): p.changeVisualShape(d.rob, li, shapeIndex=k, rgbaColor=[0.93, 0.11, 0.14, 1])
        tag = nm.split('_')[-1]; yaw, pitch = views.get(tag, (45, -22))
        imageio.imwrite(f'{OUT}/hl_{nm}.png', d.render(800, 600, yaw, pitch, 0.62))
        for k, c in enumerate(orig[li]): p.changeVisualShape(d.rob, li, shapeIndex=k, rgbaColor=list(c))
    d.close()

if __name__ == '__main__':
    todo = sys.argv[1:] or ['screenshots', 'fastest', 'sine_run', 'fk_check', 'ik_run', 'patterns', 'coast_study', 'goals', 'envs', 'highlights']
    if os.path.exists(f'{OUT}/results.json'): RES.update(json.load(open(f'{OUT}/results.json')))
    for name in todo: print('==', name); globals()[name]()
    json.dump(RES, open(f'{OUT}/' + os.environ.get('RESFILE', 'results.json'), 'w'), indent=1, default=lambda o: o.tolist() if hasattr(o, 'tolist') else float(o))

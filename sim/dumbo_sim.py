"""Dumbo in PyBullet: hand-coded gaits, logging, rendering.  Usage examples at the bottom (python3 dumbo_sim.py --help).

Control model: each leg is commanded in (alpha, beta) = (thigh angle from straight-down, knee bend).  The hip servo drives
alpha directly.  The second servo drives the knee through the four-bar (crank + pushrod); URDF trees cannot hold a closed
loop, so the knee joint is driven to beta and the crank + pushrod links are driven to the angles the four-bar solution gives
for that (alpha, beta) (legkin.crank_for).  Servo torques are recovered from the joint torques by virtual work (legkin.coupling)."""
import pybullet as p, pybullet_data, numpy as np, math, os, argparse, json
import legkin as K
HERE = os.path.dirname(os.path.abspath(__file__))
LEGS = ((1, 1, 'FL'), (1, -1, 'FR'), (-1, 1, 'RL'), (-1, -1, 'RR'))
GROUND_OFFSET = 0.0784            # base origin above the floor when standing in the CAD pose
DT = 1/500.0
TAU_SERVO = 2.8                   # N m, ~80 % of the HTD-35H stall torque (35 kg cm = 3.4 N m)
W_SERVO = 5.8                     # rad/s no-load (0.18 s / 60 deg)

# ------------------------------------------------------------------ gaits: return {tag: (alpha, beta)} at time t
PHASES = dict(
    trot=dict(FL=0.0, RR=0.0, FR=0.5, RL=0.5),
    crawl=dict(FL=0.0, RR=0.25, FR=0.5, RL=0.75),
    bound=dict(FL=0.0, FR=0.0, RL=0.5, RR=0.5),
    pace=dict(FL=0.0, RL=0.0, FR=0.5, RR=0.5),
)
def sine_gait(t, f=2.0, A=12.0, B=18.0, alpha0=0.0, beta0=22.0, pattern='trot', turn=0.0, duty_lift=1.0):
    """Sinusoidal gait.  alpha_i = alpha0 + s_i A sin(theta_i),  beta_i = beta0 + B max(0, cos(theta_i)),  theta_i = 2 pi (f t + phase_i).
    s_i = +1 for front legs, -1 for rear legs (rear pods face backward), so every foot sweeps backward while its knee is extended.
    turn in [-1, 1] scales left/right stride for steering."""
    out = {}
    for fx, fy, tag in LEGS:
        th = 2*math.pi*(f*t + PHASES[pattern][tag])
        amp = A*(1 - turn*fy)
        c = math.cos(th)
        lift = max(0.0, c)**duty_lift if c > 0 else 0.0
        out[tag] = (alpha0 + fx*amp*math.sin(th), beta0 + B*lift)
    return out

def ik_gait(t, f=2.0, stride=40.0, lift=18.0, u0=-22.0, v0=134.0, pattern='trot', duty=0.5):
    """Foot-space gait planned with inverse kinematics.  Each foot follows a closed path in its leg plane: a straight stance line
    of length `stride` at depth v0 (constant body height), then a half-sine swing arc `lift` high.  ik_plane() converts the foot
    point to (alpha, beta)."""
    out = {}
    for fx, fy, tag in LEGS:
        ph = (f*t + PHASES[pattern][tag]) % 1.0
        if ph < duty:   s = ph/duty;            du = stride*(0.5 - s);            dv = 0.0                      # stance: foot moves backward
        else:           s = (ph - duty)/(1 - duty); du = stride*(-0.5 + (1 - math.cos(math.pi*s))/2); dv = -lift*math.sin(math.pi*s)
        r = K.ik_plane(u0 + fx*du, v0 + dv)
        if r is None: raise ValueError('foot target out of reach')
        out[tag] = r
    return out

def stand(t, alpha0=0.0, beta0=22.0, **kw): return {tag: (alpha0, beta0) for *_, tag in LEGS}

def jump_gait(t, alpha0=0.0, crouch=58.0, extend=12.0, t_crouch=1.0, t_push=0.07, **kw):
    """crouch slowly, then extend all four knees at once."""
    if t < t_crouch: b = 22 + (crouch - 22)*min(1.0, t/(t_crouch*0.7))
    elif t < t_crouch + t_push: b = extend
    elif t < t_crouch + 0.25: b = 40.0
    else: b = 22.0
    return {tag: (alpha0, b) for *_, tag in LEGS}

def coast_gait(t, f=1.5, A=14.0, alpha0=4.0, beta_push=20.0, lift=22.0, push=0.25, ret=0.25, pattern='sync'):
    """Push and glide (casters down).  Each cycle: PUSH - feet on the floor sweep backward through 2A as fast as the servos allow
    (fraction `push` of the cycle); RETURN - knees fold by `lift`, legs swing forward (fraction `ret`); GLIDE - legs stay folded and
    forward while the robot coasts on its caster balls; the knees unfold over the last 8 % of the cycle, ready for the next push.
    pattern 'sync' = all four legs together, 'trot' = diagonal pairs half a cycle apart."""
    out = {}
    ph0 = dict(sync=dict(FL=0, FR=0, RL=0, RR=0), trot=PHASES['trot'], bound=PHASES['bound'])[pattern]
    for fx, fy, tag in LEGS:
        ph = (f*t + ph0[tag]) % 1.0
        if ph < push:                 s = ph/push;                 sw = 1 - 2*s;                         b = beta_push
        elif ph < push + ret:         s = (ph - push)/ret;         sw = -1 + 2*(1 - math.cos(math.pi*s))/2; b = beta_push + lift*math.sin(math.pi*min(1.0, s*2)/2)
        elif ph < 0.92:               sw = 1.0;                    b = beta_push + lift
        else:                         s = (ph - 0.92)/0.08;        sw = 1.0;                             b = beta_push + lift*(1 - s)
        out[tag] = (alpha0 + fx*A*sw, b)
    return out

def pounce_gait(t, f=1.6, stride=50.0, u0=-8.0, v_top=128.0, press=2.0, lift=18.0, hold=10.0, push=0.2, ret=0.45, pattern='sync'):
    """Pounce and glide (casters down).  PUSH (planned with IK): the feet press `press` mm into the floor and sweep straight back
    through `stride` as fast as the servos allow; the body rides on the feet, not the balls.  LIFT: knees fold by `lift` degrees with
    the hips held still, so the feet leave the floor moving backward (no braking).  SWING: hips bring the folded legs forward.
    GLIDE: legs stay forward, knees `hold` degrees more bent than at touchdown, robot coasts on the caster balls.  The knees unfold
    over the last 7 % of the cycle.  pattern: 'sync' all four together, 'trot' diagonal pairs, 'bound' front pair then rear pair."""
    out = {}
    ph0 = dict(sync=dict(FL=0, FR=0, RL=0, RR=0), trot=PHASES['trot'], bound=PHASES['bound'])[pattern]
    for fx, fy, tag in LEGS:
        ph = (f*t + ph0[tag]) % 1.0
        st = K.ik_plane(u0 + fx*stride*0.5, v_top + press); en = K.ik_plane(u0 - fx*stride*0.5, v_top + press)
        if st is None or en is None: raise ValueError('foot target out of reach')
        if ph < push:
            r = K.ik_plane(u0 + fx*stride*(0.5 - ph/push), v_top + press)
        elif ph < push + ret:
            s = (ph - push)/ret
            if s < 0.3: r = (en[0], en[1] + lift*(s/0.3))
            else:       q = (1 - math.cos(math.pi*(s - 0.3)/0.7))/2; r = (en[0] + (st[0] - en[0])*q, en[1] + lift + (st[1] + hold - en[1] - lift)*q)
        elif ph < 0.93: r = (st[0], st[1] + hold)
        else:           r = (st[0], st[1] + hold*(1 - (ph - 0.93)/0.07))
        if r is None: raise ValueError('foot target out of reach')
        out[tag] = r
    return out

GAITS = dict(sine=sine_gait, ik=ik_gait, stand=stand, jump=jump_gait, coast=coast_gait, pounce=pounce_gait)

# ------------------------------------------------------------------ world
class Dumbo:
    def __init__(self, gui=False, shell=True, env='flat', casters='up', mu_floor=None, mu_ball=None, caster_z=None):
        self.cid = p.connect(p.GUI if gui else p.DIRECT)
        p.setAdditionalSearchPath(pybullet_data.getDataPath())
        p.resetSimulation(); p.setGravity(0, 0, -9.81); p.setTimeStep(DT)
        p.setPhysicsEngineParameter(numSolverIterations=150)
        self.env = env; self.wind = np.zeros(3)
        self.plane = p.loadURDF('plane.urdf')
        if mu_floor is not None: p.changeDynamics(self.plane, -1, lateralFriction=mu_floor)
        self.obstacles = []
        if env == 'slope':
            p.resetBasePositionAndOrientation(self.plane, [0, 0, 0], p.getQuaternionFromEuler([0, -math.radians(5), 0]))   # 5 deg uphill in +x
        if env == 'bumps':
            rng = np.random.default_rng(3)
            for i in range(14):
                x = 0.25 + 0.12*i + rng.uniform(-0.02, 0.02); h = rng.uniform(0.0015, 0.004)
                col = p.createCollisionShape(p.GEOM_BOX, halfExtents=[0.012, 0.35, h]); vis = p.createVisualShape(p.GEOM_BOX, halfExtents=[0.012, 0.35, h], rgbaColor=[0.85, 0.55, 0.2, 1])
                self.obstacles.append(p.createMultiBody(0, col, vis, [x, 0, h]))
        if env == 'wind': self.wind = np.array([-1.5, 1.0, 0.0])            # N, constant head/cross wind on the mantle
        base = 'dumbo_nocasters' if casters == 'none' else 'dumbo'
        urdf = os.path.join(HERE, base + ('.urdf' if shell else '_noshell.urdf'))
        z0 = GROUND_OFFSET + 0.012
        self.rob = p.loadURDF(urdf, [0, 0, z0], flags=p.URDF_USE_INERTIA_FROM_FILE)
        self.j = {p.getJointInfo(self.rob, i)[1].decode(): i for i in range(p.getNumJoints(self.rob))}
        self.link_mass = [p.getDynamicsInfo(self.rob, i)[0] for i in range(-1, p.getNumJoints(self.rob))]
        self.mass = sum(self.link_mass)
        self.casters = casters; self.caster_z = caster_z      # caster_z (m): slide position override, 0 = fully down, 0.030 = fully raised
        for i in range(p.getNumJoints(self.rob)): p.setJointMotorControl2(self.rob, i, p.VELOCITY_CONTROL, force=0)
        if mu_ball is not None and casters != 'none':
            for *_, tag in LEGS: p.changeDynamics(self.rob, self.j[f'caster_slide_{tag}'], lateralFriction=mu_ball)
        self.t = 0.0; self.log = []; self.light = False
        self.set_pose(stand(0), reset=True)

    # -------------- commands
    def set_pose(self, cmd, reset=False):
        """cmd = {tag: (alpha, beta)} desired.  The two servos of each leg (hip angle, crank angle) are slewed toward the desired pose at no
        more than the servo's no-load speed W_SERVO; the knee bend that results from the limited crank angle comes from the four-bar."""
        if reset or not hasattr(self, 'servo'): self.servo = {}
        self.cmd = {}
        for fx, fy, tag in LEGS:
            a_d, b_d = cmd[tag]
            K.joint_targets(a_d, b_d)                                   # raises if the desired pose is outside the servo / four-bar limits
            phi_d = K.crank_for(a_d, b_d)[0]
            if tag not in self.servo: a, phi, b = a_d, phi_d, b_d
            else:
                a0, phi0, b0 = self.servo[tag]; step = math.degrees(W_SERVO)*DT
                a = a0 + max(-step, min(step, a_d - a0)); phi = phi0 + max(-step, min(step, phi_d - phi0)); b = b0
                for _ in range(3):                                      # Newton: knee bend that matches the (rate-limited) crank angle
                    r = K.crank_for(a, b)
                    if r is None: b = b_d; break
                    b += (phi - r[0])*K.coupling(a, b)[0]
            self.servo[tag] = (a, phi, b); self.cmd[tag] = (a, b)
            qh, qk, qc, qr = K.joint_targets(a, b)
            g = abs(K.coupling(a, b)[0])
            tg = ((f'hip_{tag}', qh, TAU_SERVO, 20.0), (f'knee_{tag}', qk, TAU_SERVO/g, 40.0), (f'crank_{tag}', qc, 1.0, 40.0), (f'rod_{tag}', qr, 1.0, 40.0))
            for name, q, tau, w in tg:
                if reset: p.resetJointState(self.rob, self.j[name], q)
                p.setJointMotorControl2(self.rob, self.j[name], p.POSITION_CONTROL, targetPosition=q, force=tau, maxVelocity=w, positionGain=0.35, velocityGain=1.0)
            if self.casters == 'none': continue
            cz = self.caster_z if self.caster_z is not None else (0.030 if self.casters == 'up' else 0.0)
            if reset: p.resetJointState(self.rob, self.j[f'caster_slide_{tag}'], cz)
            p.setJointMotorControl2(self.rob, self.j[f'caster_slide_{tag}'], p.POSITION_CONTROL, targetPosition=cz, force=200, positionGain=0.3)

    def com(self):
        """centroid (centre of mass of the whole robot), world coords."""
        pos, _ = p.getBasePositionAndOrientation(self.rob)
        bc = np.array(p.getDynamicsInfo(self.rob, -1)[3]); R = np.array(p.getMatrixFromQuaternion(p.getBasePositionAndOrientation(self.rob)[1])).reshape(3, 3)
        # getBasePositionAndOrientation returns the COM frame of the base in PyBullet
        tot = self.link_mass[0]*np.array(pos)
        for i in range(p.getNumJoints(self.rob)): tot = tot + self.link_mass[i + 1]*np.array(p.getLinkState(self.rob, i)[0])
        return tot/self.mass

    def step(self, record=True):
        if self.wind.any(): p.applyExternalForce(self.rob, -1, self.wind.tolist(), [0, 0, 0.04], p.LINK_FRAME)
        p.stepSimulation(); self.t += DT
        if record:
            row = dict(t=self.t, com=self.com())
            pos, orn = p.getBasePositionAndOrientation(self.rob); row['rpy'] = p.getEulerFromQuaternion(orn)
            for fx, fy, tag in (() if self.light else LEGS):
                a, b = self.cmd[tag]
                sh, sk = p.getJointState(self.rob, self.j[f'hip_{tag}']), p.getJointState(self.rob, self.j[f'knee_{tag}'])
                dbdphi, dbda = K.coupling(a, b)
                # measured joint state -> servo coordinates.  hip servo angle = q_hip; crank servo angle from the four-bar at the measured (alpha, beta)
                alpha_m = K.ALPHA0 - math.degrees(sh[0]); beta_m = K.BETA0 + math.degrees(sk[0])
                r = K.crank_for(alpha_m, beta_m); phi_m = (r[0] - K.PHI0) if r else float('nan')
                # joint torques act on (q_hip, q_knee); alpha = 15 - q_hip, beta = 29 + q_knee  ->  tau_alpha = -tau_qh, tau_beta = tau_qk
                tau_a, tau_b = -sh[3], sk[3]
                row[tag] = dict(hip_deg=math.degrees(sh[0]), crank_deg=phi_m, knee_deg=beta_m, hip_w=sh[1], knee_w=sk[1],
                                hip_tau=-(tau_a + tau_b*dbda), crank_tau=tau_b*dbdphi, cmd_hip=K.ALPHA0 - a, cmd_knee=b)
            self.log.append(row)

    def run(self, gait, T, t_ramp=0.6, frame_cb=None, fps=30, settle=0.4, **kw):
        g = GAITS[gait] if isinstance(gait, str) else gait
        for _ in range(int(settle/DT)): self.step(record=False)
        self.t = 0.0; n = int(T/DT); every = int(round(1/(fps*DT)))
        base = stand(0, **{k: v for k, v in kw.items() if k in ('alpha0', 'beta0')}) if gait in ('sine',) else stand(0)
        for i in range(n):
            cmd = g(self.t, **kw)
            if self.t < t_ramp and gait in ('sine', 'ik', 'coast', 'pounce'):            # blend from standing into the gait over the first t_ramp seconds
                w = self.t/t_ramp; cmd = {k: (base[k][0] + w*(cmd[k][0] - base[k][0]), base[k][1] + w*(cmd[k][1] - base[k][1])) for k in cmd}
            self.set_pose(cmd); self.step()
            if frame_cb and i % every == 0: frame_cb(self)
        return self.log

    # -------------- rendering
    def render(self, w=960, h=540, yaw=40, pitch=-18, dist=0.75, target=None, follow=True, fov=45):
        c = self.com(); tgt = [c[0], c[1], 0.07] if follow and target is None else (target or [0, 0, 0.07])
        V = p.computeViewMatrixFromYawPitchRoll(tgt, dist, yaw, pitch, 0, 2)
        Pm = p.computeProjectionMatrixFOV(fov, w/h, 0.02, 10)
        img = p.getCameraImage(w, h, V, Pm, renderer=p.ER_TINY_RENDERER, shadow=1, lightDirection=[0.4, -0.6, 1.0])
        return np.reshape(img[2], (h, w, 4))[:, :, :3].astype(np.uint8)

    def close(self): p.disconnect(self.cid)

def speed_of(log, t0=1.5):
    """average forward speed of the centroid over the steady part of a run (t > t0), from a straight-line fit start -> end."""
    L = [r for r in log if r['t'] >= t0]
    d = L[-1]['com'] - L[0]['com']; T = L[-1]['t'] - L[0]['t']
    return d[0]/T, d[1]/T, float(np.hypot(d[0], d[1])/T)

if __name__ == '__main__':
    ap = argparse.ArgumentParser(); ap.add_argument('--gait', default='sine'); ap.add_argument('--T', type=float, default=6.0)
    ap.add_argument('--gui', action='store_true'); ap.add_argument('--env', default='flat'); ap.add_argument('--casters', default='up')
    ap.add_argument('--kw', default='{}', help='JSON gait parameters, e.g. \'{"f":2.5,"A":14}\'')
    a = ap.parse_args()
    d = Dumbo(gui=a.gui, env=a.env, casters=a.casters)
    log = d.run(a.gait, a.T, **json.loads(a.kw))
    vx, vy, v = speed_of(log)
    print(f'mass {d.mass:.3f} kg | forward speed {vx:.3f} m/s (lateral {vy:+.3f}) | final COM {log[-1]["com"].round(3)}')

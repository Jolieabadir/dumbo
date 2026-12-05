#!/usr/bin/env python3
"""Dumbo tricks (ported from the PyBullet simulation, Dec 4 2026).

    cd ~/dumbo && python3 tricks.py            (add --dry to print targets without moving servos)

Starts standing and HOLDING. Uses dumbo_calib.json (straight positions + knee directions), same as dumbo.py.
If a crank or pushrod was re-assembled, run cal.py first: the saved straight positions will be off.

Casters OFF:   1 sit   2 bow   3 push-ups   4 lie down   5 wiggle   6 rock   7 wave   8 tippy taps   9 turn in place
Casters DOWN:  0 spin on the casters
WALK (simulated gaits; r reverses):  t trot, casters down   y trot, casters off   b bound, casters down
                                     p push and glide in pairs   o push and glide all four (both casters down)
  s      back to standing (also stops a looping trick)
  + / -  speed  (starts at 0.4 of the simulated speed)
  ] / [  size   (starts at 0.6 of the simulated motion)
  w / x  stand taller / lower (crank degrees past straight, starts at 10 like dumbo.py)
  l / j  LEG LIFT: extra crank degrees on whichever legs are being lifted (wave paw, stepping legs); starts at 30, j down to 0 = off
  g / f  knees fold more / less during tricks (starts at 1.6)
  e / d  feet further out / further in (hip angle, starts at 20 deg out)
  r      reverse turn / spin direction
  h      flip hips        k  flip knees   (if a joint moves the wrong way; not saved)
  z      EMERGENCY all motors off (s re-arms and stands)        q  quit (stands, holds)
"""
import curses, json, math, os, sys, time

DRY = "--dry" in sys.argv
HERE = os.path.dirname(os.path.abspath(__file__))
CAL = json.load(open(os.path.join(HERE, "dumbo_calib.json")))
U = 1000 / 240.0                         # servo units per degree
DT = 0.03
MOVE, VOLT_READ, LOAD = 1, 27, 31
SIGN = {"FL": dict(hip=+1, knee=+1), "RL": dict(hip=+1, knee=-1),
        "FR": dict(hip=-1, knee=-1), "RR": dict(hip=-1, knee=+1)}
LEGS = ((1, 1, "FL"), (1, -1, "FR"), (-1, 1, "RL"), (-1, -1, "RR"))      # (front/rear, left/right, name)
PHASES = dict(trot=dict(FL=0.0, RR=0.0, FR=0.5, RL=0.5), bound=dict(FL=0.0, FR=0.0, RL=0.5, RR=0.5))
IDS = sorted([c["hip_id"] for c in CAL.values()] + [c["crank_id"] for c in CAL.values()])

# ---------------------------------------------------------------- four-bar knee (numbers from params.json FB4)
CU, CV, R_CR, ROD, LA, LB, LEN = -27.1, 1.5, 25.5, 70.926898, 31.0, 20.0, 70.0

def crank_phi(alpha, beta):
    """crank angle (deg) that puts the knee at bend beta with the thigh at alpha (deg from straight down). None = can't reach."""
    a, s = math.radians(alpha), math.radians(alpha - beta)
    ku, kv = LEN*math.sin(a), LEN*math.cos(a)
    pu = ku + LA*math.sin(s) - LB*math.cos(s)                 # pushrod lug on the shank
    pv = kv + LA*math.cos(s) + LB*math.sin(s)
    du, dv = pu - CU, pv - CV
    d = math.hypot(du, dv)
    if d > R_CR + ROD or d < abs(ROD - R_CR):
        return None
    x = (R_CR**2 - ROD**2 + d*d)/(2*d)
    h = math.sqrt(max(R_CR**2 - x*x, 0.0))
    eu, ev = du/d, dv/d
    t1 = (CU + x*eu - h*ev, CV + x*ev + h*eu)
    t2 = (CU + x*eu + h*ev, CV + x*ev - h*eu)
    tu, tv = t1 if t1[0] > t2[0] else t2                      # crank tip forward of the crank axis
    return math.degrees(math.atan2(tv - CV, tu - CU))

def beta_min(alpha):
    b = 0.0
    while crank_phi(alpha, b) is None and b < 60:
        b += 0.5
    return b

PHI_STRAIGHT = crank_phi(0.0, beta_min(0.0))                  # crank angle with the leg as straight as it goes, thigh vertical

def crank_bend(alpha, beta):
    """crank degrees past the straight position (what dumbo.py calls bend + lift)."""
    beta = max(beta, beta_min(alpha) + 0.5)
    return PHI_STRAIGHT - crank_phi(alpha, beta)

# ---------------------------------------------------------------- tricks: t -> {leg: (alpha, beta)}
STAND = (4.0, 25.0)
LIFT = {}                                # leg -> 0..1, how far that leg is into a lift right now (set by the tricks)

def fit(a, b):
    a = max(-15.0, min(45.0, a))
    lo = max(1.0, a + 11.0) if a > -8 else 1.0
    return (a, max(lo, min(70.0, b)))

def smooth(x):
    x = max(0.0, min(1.0, x))
    return 0.5 - 0.5*math.cos(math.pi*x)

def pose(FL=STAND, FR=STAND, RL=STAND, RR=STAND):
    return dict(FL=fit(*FL), FR=fit(*FR), RL=fit(*RL), RR=fit(*RR))

def allp(a, b):
    return pose((a, b), (a, b), (a, b), (a, b))

def keyframes(t, keys):
    if t <= keys[0][0]:
        return dict(keys[0][1])
    for (t0, p0), (t1, p1) in zip(keys, keys[1:]):
        if t <= t1:
            w = smooth((t - t0)/(t1 - t0))
            return {k: (p0[k][0] + w*(p1[k][0] - p0[k][0]), p0[k][1] + w*(p1[k][1] - p0[k][1])) for k in p0}
    return dict(keys[-1][1])

def spin(t, f, A, B, alpha0, beta0, direction=1.0):
    out = {}
    for fx, fy, tag in LEGS:                                  # front pair together, then rear pair
        th = 2*math.pi*(f*t + PHASES["bound"][tag])
        LIFT[tag] = max(0.0, math.cos(th))
        out[tag] = fit(alpha0 + fx*(-fy*direction)*A*math.sin(th), beta0 + B*max(0.0, math.cos(th)))
    return out

def sit(t, d=1.0):
    P = pose(FL=(0, 11), FR=(0, 11), RL=(5, 70), RR=(5, 70))
    return keyframes(t, [(0.3, allp(*STAND)), (1.3, P), (2.8, P), (3.8, allp(*STAND))])

def bow(t, d=1.0):
    P = pose(FL=(5, 70), FR=(5, 70), RL=(0, 11), RR=(0, 11))
    return keyframes(t, [(0.3, allp(*STAND)), (1.2, P), (2.4, P), (3.3, allp(*STAND))])

def pushups(t, d=1.0):
    return allp(4.0, 16.0 + 54.0*(0.5 - 0.5*math.cos(2*math.pi*1.0*max(0.0, t - 0.3))))

def liedown(t, d=1.0):
    P = allp(0, 70)
    return keyframes(t, [(0.3, allp(*STAND)), (1.5, P), (3.0, P), (4.2, allp(*STAND))])

def wiggle(t, d=1.0):
    s = 22.0*smooth((t - 0.2)/0.5)*smooth((4.2 - t)/0.5)*math.sin(2*math.pi*1.5*t)
    return pose(FL=(4, 40 + s), RL=(4, 40 + s), FR=(4, 40 - s), RR=(4, 40 - s))

def rock(t, d=1.0):
    s = 14.0*smooth((t - 0.2)/0.5)*smooth((4.2 - t)/0.5)*math.sin(2*math.pi*0.8*t)
    return pose(FL=(4, 40 + s), FR=(4, 40 + s), RL=(4, 40 - s), RR=(4, 40 - s))

def wave(t, d=1.0):
    lean = pose(FL=(2, 14), FR=(2, 30), RL=(8, 53), RR=(8, 39))
    up = dict(lean, FR=fit(6, 70))
    keys = [(0.3, allp(*STAND)), (1.1, lean), (1.6, up)]
    tt = 1.6
    for _ in range(3):
        keys += [(tt + 0.25, dict(lean, FR=fit(25, 62))), (tt + 0.5, up)]
        tt += 0.5
    keys += [(tt + 0.5, lean), (tt + 1.3, allp(*STAND))]
    P = keyframes(t, keys)
    LIFT["FR"] = max(0.0, min(1.0, (P["FR"][1] - 30.0)/20.0))
    return P

def taps(t, d=1.0):
    for _, _, tag in LEGS:
        LIFT[tag] = max(0.0, math.cos(2*math.pi*(2.5*t + PHASES["trot"][tag])))
    return {tag: (4.0, 25.0 + 14.0*LIFT[tag]) for _, _, tag in LEGS}

def turn(t, d=1.0):
    return spin(t, 1.52, 7.86, 10.33, 3.89, 26.79, d)

def caster_spin(t, d=1.0):
    return spin(t, 3.38, 12.47, 19.17, 3.02, 18.87, d)

def sine_walk(t, d, f, A, B, alpha0, beta0, pattern):
    out = {}
    for fx, fy, tag in LEGS:
        th = 2*math.pi*(f*t + PHASES[pattern][tag])
        LIFT[tag] = max(0.0, math.cos(th))
        out[tag] = fit(alpha0 + d*fx*A*math.sin(th), beta0 + B*max(0.0, math.cos(th)))
    return out

def glide_walk(t, d, f, A, alpha0, beta_push, lift, push, ret, pattern):
    out = {}
    for fx, fy, tag in LEGS:                                  # push, fold and swing forward, glide folded, unfold
        ph = (f*t + (PHASES[pattern][tag] if pattern else 0.0)) % 1.0
        if ph < push:
            sw, b = 1 - 2*ph/push, beta_push
        elif ph < push + ret:
            x = (ph - push)/ret
            sw, b = -math.cos(math.pi*x), beta_push + lift*math.sin(math.pi*min(1.0, x*2)/2)
        elif ph < 0.92:
            sw, b = 1.0, beta_push + lift
        else:
            sw, b = 1.0, beta_push + lift*(1 - (ph - 0.92)/0.08)
        LIFT[tag] = max(0.0, min(1.0, (b - beta_push)/lift))
        out[tag] = fit(alpha0 + d*fx*A*sw, b)
    return out

def trot_down(t, d=1.0):
    return sine_walk(t, d, 3.29, 11.12, 14.97, 4.15, 24.01, "trot")

def trot_off(t, d=1.0):
    return sine_walk(t, d, 2.19, 12.92, 16.39, 3.97, 25.64, "trot")

def bound_down(t, d=1.0):
    return sine_walk(t, d, 3.9, 10.87, 12.85, -1.2, 20.03, "bound")

def glide_pairs(t, d=1.0):
    return glide_walk(t, d, 2.95, 13.15, -0.9, 24.52, 16.99, 0.32, 0.26, "trot")

def glide_all(t, d=1.0):
    return glide_walk(t, d, 2.76, 7.33, 0.47, 25.15, 13.56, 0.24, 0.16, None)

# key -> (name, function, duration in s or None = loops until 's')
TRICKS = {"1": ("sit", sit, 4.0), "2": ("bow", bow, 3.6), "3": ("push-ups", pushups, 4.3), "4": ("lie down", liedown, 4.6),
          "5": ("wiggle", wiggle, 4.5), "6": ("rock", rock, 4.5), "7": ("wave", wave, 5.0), "8": ("tippy taps", taps, None),
          "9": ("turn in place (casters off)", turn, None), "0": ("spin on the casters (casters DOWN)", caster_spin, None),
          "t": ("WALK trot, casters DOWN (sim 0.39 m/s)", trot_down, None), "y": ("WALK trot, casters off (sim 0.26 m/s)", trot_off, None),
          "b": ("WALK bound, casters DOWN", bound_down, None), "p": ("WALK push and glide, pairs, casters DOWN", glide_pairs, None),
          "o": ("WALK push and glide, all four, casters DOWN", glide_all, None)}

def servo_targets(P, size, hflip, kflip, sb=10.0, sp=20.0, kg=1.6, lf=0.0):
    """{leg: (alpha, beta)} -> {servo id: position}. size scales the motion away from the standing pose."""
    out = {}
    for fx, _, leg in LEGS:
        a = STAND[0] + size*(P[leg][0] - STAND[0])
        b = STAND[1] + size*(P[leg][1] - STAND[1])
        a, b = fit(a, b)
        c, sg = CAL[leg], SIGN[leg]
        hip_fwd = fx*(a + sp)                                        # thigh angle toward the front of the robot
        h = c["hip_straight"] + hflip*sg["hip"]*hip_fwd*U
        bend = max(0.0, kg*(crank_bend(a, b) - crank_bend(*STAND)) + sb + c.get("trim_bend", 0.0) + lf*LIFT.get(leg, 0.0))   # standing = sb crank degrees past straight, like dumbo.py
        k = c["crank_straight"] + kflip*c.get("knee_dir", sg["knee"])*bend*U
        out[c["hip_id"]] = max(c["hip_straight"] - 40*U, min(c["hip_straight"] + 40*U, h))
        out[c["crank_id"]] = max(c["crank_straight"] - 140*U, min(c["crank_straight"] + 140*U, k))
    return out

class Robot:
    def __init__(self):
        if DRY:
            return
        import serial
        from servo import find_port, send, query, le16, BAUD
        self._send, self._query, self._le16 = send, query, le16
        self.ser = serial.Serial(find_port(), BAUD, timeout=0.02)
        time.sleep(0.1)
    def move(self, sid, pos, ms):
        if not DRY:
            self._send(self.ser, sid, MOVE, self._le16(int(round(max(0, min(1000, pos))))) + self._le16(int(ms)))
    def torque(self, sid, on):
        if not DRY:
            self._send(self.ser, sid, LOAD, [1 if on else 0])
    def volt(self):
        if DRY:
            return None
        r = self._query(self.ser, IDS[0], VOLT_READ, 2)
        return (r[0] | r[1] << 8)/1000 if r and len(r) >= 2 else None

def run(scr, robot):
    curses.curs_set(0)
    scr.nodelay(True)
    speed, size, direction, hflip, kflip, sb = 0.4, 0.6, 1.0, -1, 1, 10.0
    lf = 30.0                                             # extra crank degrees on any leg that is being lifted
    kg = 1.6                                              # knee gain: how hard the cranks fold for a lift
    sp = 20.0                                             # hips swung outward (deg) so the feet sit under the corners
    cur, t, limp = None, 0.0, False
    msg = "Standing. Pick a trick."
    stand = allp(*STAND)
    for i, v in servo_targets(stand, 1.0, hflip, kflip, sb, sp, kg).items():
        robot.move(i, v, 2500)
    time.sleep(0 if DRY else 2.6)
    volt, last_v = robot.volt(), time.time()
    while True:
        t0 = time.time()
        while True:
            k = scr.getch()
            if k == -1:
                break
            ch = chr(k) if 0 < k < 256 else ""
            if ch == "q":
                for i, v in servo_targets(stand, 1.0, hflip, kflip, sb, sp, kg).items():
                    robot.move(i, v, 1500)
                return
            if ch == "z":
                for i in IDS:
                    robot.torque(i, False)
                limp, cur = True, None
                msg = "MOTORS OFF. s re-arms and stands."
            elif ch == "s":
                if limp:
                    for i in IDS:
                        robot.torque(i, True)
                    limp = False
                cur = None
                for i, v in servo_targets(stand, 1.0, hflip, kflip, sb, sp, kg).items():
                    robot.move(i, v, 1200)
                msg = "Standing."
            elif ch in TRICKS and not limp:
                cur, t = TRICKS[ch], 0.0
                msg = "Doing: " + cur[0]
            elif ch in "+=":
                speed = min(1.0, speed + 0.1)
            elif ch == "-":
                speed = max(0.1, speed - 0.1)
            elif ch == "]":
                size = min(1.0, size + 0.1)
            elif ch == "[":
                size = max(0.2, size - 0.1)
            elif ch == "w":
                sb = max(0.0, sb - 2.0)
            elif ch == "x":
                sb = min(40.0, sb + 2.0)
            elif ch == "l":
                lf = min(110.0, lf + 5.0)
            elif ch == "j":
                lf = max(0.0, lf - 5.0)
            elif ch == "g":
                kg = min(3.0, kg + 0.2)
            elif ch == "f":
                kg = max(0.6, kg - 0.2)
            elif ch == "e":
                sp = min(36.0, sp + 2.0)
            elif ch == "d":
                sp = max(-20.0, sp - 2.0)
            elif ch == "r":
                direction = -direction
            elif ch == "h":
                hflip = -hflip
            elif ch == "k":
                kflip = -kflip
        if cur and not limp:
            name, fn, dur = cur
            t += DT*speed
            if dur is not None and t >= dur:
                cur, P, msg = None, stand, "Done: " + name + ". Standing."
            else:
                LIFT.clear()
                P = fn(t, direction)
                g = smooth(t/0.5)                             # ease into looping tricks
                P = {leg: (STAND[0] + g*(P[leg][0] - STAND[0]), STAND[1] + g*(P[leg][1] - STAND[1])) for leg in P}
            for i, v in servo_targets(P, size, hflip, kflip, sb, sp, kg, lf).items():
                robot.move(i, v, int(DT*1000*1.5))
        if time.time() - last_v > 5:
            volt, last_v = robot.volt(), time.time()
        scr.erase()
        lines = ["DUMBO TRICKS" + ("   (DRY RUN: no servos)" if DRY else ""), "",
                 "casters OFF: 1 sit  2 bow  3 push-ups  4 lie down  5 wiggle  6 rock  7 wave  8 taps  9 turn",
                 "casters DOWN: 0 spin        s stand   z MOTORS OFF   q quit",
                 "WALK (r = reverse): t trot casters down   y trot casters off   b bound   p glide pairs   o glide all", "",
                 f"speed {speed:.1f} (+ -)   size {size:.1f} (] [)   direction {'left' if direction > 0 else 'right'} (r)",
                 f"stand bend {sb:.0f} (w taller, x lower)   feet spread {sp:.0f} (e out, d in)   knee lift {kg:.1f} (g more, f less)",
                 f"LEG LIFT {lf:.0f} deg extra on lifted legs (l more, j less)",
                 "" +
                 f"hips {'flipped' if hflip < 0 else 'normal'} (h)   knees {'flipped' if kflip < 0 else 'normal'} (k)"
                 + (f"   battery {volt:.2f} V" if volt else ""), "", msg]
        for n, ln in enumerate(lines):
            try:
                scr.addstr(n, 0, ln[:curses.COLS - 1])
            except curses.error:
                pass
        scr.refresh()
        time.sleep(max(0.0, DT - (time.time() - t0)))

if __name__ == "__main__":
    if "--table" in sys.argv:                                 # print the servo targets for each trick, no robot needed
        for key, (name, fn, dur) in TRICKS.items():
            lo, hi = {}, {}
            for n in range(int((dur or 3.0)/0.02)):
                for i, v in servo_targets(fn(n*0.02, 1.0), 1.0, 1, 1).items():
                    lo[i] = min(lo.get(i, v), v)
                    hi[i] = max(hi.get(i, v), v)
            print(f"{key} {name:36s}", "  ".join(f"{i}:{lo[i]:.0f}-{hi[i]:.0f}" for i in IDS))
    else:
        curses.wrapper(run, Robot())

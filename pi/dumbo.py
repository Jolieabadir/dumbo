#!/usr/bin/env python3
"""Dumbo: walking + per-joint control in one, with a saved baseline pose for each gait.

    cd ~/dumbo && python3 dumbo.py

Starts standing and HOLDING. TAB switches between DRIVE keys and JOINT keys.
Each gait (crawl / trot / sync) has its own saved baseline: walk settings + an offset for every
joint. Baselines live in dumbo_gaits.json; straight positions stay in dumbo_calib.json (cal.py).

Always
  TAB      switch DRIVE / JOINT keys          SPACE   walk / stop
  g        next gait (loads its saved baseline)
  p        SAVE this gait's baseline (settings + joint offsets) and the knee directions
  z        EMERGENCY all motors off (SPACE re-arms)      q   quit (stands, holds)

DRIVE keys
  up/down faster/slower   left/right turn   c straight   b fwd/back
  ] [ stride   = - lift   w s height   e d front up/down   r f rear up/down   0 reload saved baseline
  h flip hips   k flip all knees   1-4 flip one knee (1 FR, 2 FL, 3 RR, 4 RL)

JOINT keys (adjust one joint's offset for THIS gait, live, even while walking)
  1-8 or up/down pick joint   left/right +-10 (2.4 deg)   [ ] +-1   , . +-40
  o  zero this joint's offset     O  zero all offsets for this gait
  t  motor off this joint: pose it by hand, press t again to keep that as its offset
"""
import curses, json, math, os, time
import serial
from servo import find_port, send, query, le16, s16, BAUD

HERE = os.path.dirname(os.path.abspath(__file__))
CALF = os.path.join(HERE, "dumbo_calib.json")
GAITF = os.path.join(HERE, "dumbo_gaits.json")
CAL = json.load(open(CALF))
U = 1000 / 240.0                       # servo units per degree
DT = 0.03
MOVE, TEMP_READ, VOLT_READ, POS_READ, LOAD = 1, 26, 27, 28, 31

SIGN = {"FL": dict(hip=+1, knee=+1), "RL": dict(hip=+1, knee=-1),
        "FR": dict(hip=-1, knee=-1), "RR": dict(hip=-1, knee=+1)}
LEFT = ("FL", "RL")
GAITS = {"crawl": ({"FL": 0.0, "RR": 0.25, "FR": 0.5, "RL": 0.75}, 0.25),
         "trot":  ({"FL": 0.0, "RR": 0.0, "FR": 0.5, "RL": 0.5}, 0.5),
         "sync":  ({"FL": 0.0, "RR": 0.0, "FR": 0.0, "RL": 0.0}, 0.5)}
ORDER = ["crawl", "trot", "sync"]
DEFAULTS = dict(period=4.0, stride=3.0, lift=8.0, bend=8.0, turn=0.0, front=0.0, rear=4.0)
LIMITS = dict(period=(0.8, 10.0), stride=(1.0, 25.0), lift=(3.0, 35.0), bend=(0.0, 40.0),
              turn=(-1.0, 1.0), front=(-20.0, 20.0), rear=(-20.0, 20.0))
SAVED_KEYS = ("period", "stride", "lift", "bend", "front", "rear")

JOINTS = {}                            # id -> (leg, "hip"/"crank")
for _leg, _c in CAL.items():
    JOINTS[_c["hip_id"]] = (_leg, "hip")
    JOINTS[_c["crank_id"]] = (_leg, "crank")
IDS = sorted(JOINTS)
OFF_MAX = 150                          # max joint offset from the gait's computed pose (units, ~36 deg)


def clamp(v, lo, hi):
    return max(lo, min(hi, v))


def load_gaits():
    try:
        g = json.load(open(GAITF))
    except (OSError, ValueError):
        g = {}
    for name in ORDER:
        e = g.setdefault(name, {})
        e["params"] = dict(DEFAULTS, **{k: v for k, v in e.get("params", {}).items() if k in SAVED_KEYS})
        e["offsets"] = {int(k): int(v) for k, v in e.get("offsets", {}).items()}
    return g


def save_all(gaits):
    out = {n: {"params": {k: gaits[n]["params"][k] for k in SAVED_KEYS},
               "offsets": {str(i): o for i, o in gaits[n]["offsets"].items() if o}} for n in ORDER}
    json.dump(out, open(GAITF, "w"), indent=1)
    json.dump(CAL, open(CALF, "w"), indent=1)


class Robot:
    def __init__(self):
        self.ser = serial.Serial(find_port(), BAUD, timeout=0.02)
        time.sleep(0.1)

    def move(self, sid, pos, ms):
        send(self.ser, sid, MOVE, le16(int(round(clamp(pos, 0, 1000)))) + le16(int(ms)))

    def torque(self, sid, on):
        send(self.ser, sid, LOAD, [1 if on else 0])

    def pos(self, sid):
        r = query(self.ser, sid, POS_READ, 2)
        return None if r is None or len(r) < 2 else s16(r)

    def temp(self, sid):
        r = query(self.ser, sid, TEMP_READ, 1)
        return r[0] if r else None

    def volt(self):
        r = query(self.ser, IDS[0], VOLT_READ, 2)
        return (r[0] | r[1] << 8) / 1000 if r and len(r) >= 2 else None


def joint_targets(phase, s, gain, kflip, hflip, gait, offsets):
    """id -> servo target. gain 0..1 scales stride + lift (0 = standing). offsets: id -> units."""
    offs, duty = GAITS[gait]
    out = {}
    for leg, c in CAL.items():
        side = (1 + s["turn"]) if leg in LEFT else (1 - s["turn"])     # turn<0 = left
        amp = s["stride"] * side * s["dir"] * gain
        p = (phase - offs[leg]) % 1.0
        if p < duty:
            x = p / duty
            hip = -amp * math.cos(math.pi * x)
            lift = s["lift"] * gain * math.sin(math.pi * x)
        else:
            x = (p - duty) / (1 - duty)
            hip = amp * (1 - 2 * x)
            lift = 0.0
        end = s["front"] if leg[0] == "F" else s["rear"]
        knee = max(0.0, s["bend"] + c.get("trim_bend", 0.0) + end) + lift
        sg = SIGN[leg]
        h = c["hip_straight"] + hflip * sg["hip"] * hip * U + offsets.get(c["hip_id"], 0)
        k = c["crank_straight"] + kflip * c.get("knee_dir", sg["knee"]) * knee * U + offsets.get(c["crank_id"], 0)
        out[c["hip_id"]] = clamp(h, c["hip_straight"] - 40 * U, c["hip_straight"] + 40 * U)
        out[c["crank_id"]] = clamp(k, c["crank_straight"] - 70 * U, c["crank_straight"] + 70 * U)
    return out


def run(scr, robot):
    curses.curs_set(0)
    scr.keypad(True)
    scr.nodelay(True)

    gaits = load_gaits()
    gait = "crawl"
    s = dict(gaits[gait]["params"], turn=0.0, dir=1)
    cur = dict(s)
    offsets = dict(gaits[gait]["offsets"])           # live offsets for the current gait
    kflip, hflip = 1, 1
    mode = "DRIVE"
    walking, all_limp = False, False
    limp = set()                                      # joints with motor off (posing by hand)
    gain, phase = 0.0, 0.0
    sel = IDS[0]
    pos = {i: None for i in IDS}
    temp = {i: None for i in IDS}
    volt, last_slow, rr = robot.volt(), 0.0, 0
    dirty = False
    msg = "Standing. SPACE walks. TAB = joint keys. p saves this gait's baseline."

    tg = joint_targets(0.0, cur, 0.0, kflip, hflip, gait, offsets)
    for i, v in tg.items():
        robot.move(i, v, 2500)
    time.sleep(2.6)

    def switch_gait(name):
        nonlocal gait, offsets, s, dirty
        gait = name
        offsets = dict(gaits[gait]["offsets"])
        s.update({k: gaits[gait]["params"][k] for k in SAVED_KEYS})
        dirty = False

    def rearm():
        nonlocal all_limp
        for i in IDS:
            robot.torque(i, True)
        limp.clear(); all_limp = False
        tg0 = joint_targets(phase, cur, 0.0, kflip, hflip, gait, offsets)
        for i, v in tg0.items():
            robot.move(i, v, 1500)
        time.sleep(1.5)

    while True:
        t_loop = time.time()

        while True:
            k = scr.getch()
            if k == -1:
                break
            # ---------- keys that work in both modes ----------
            if k == ord("q"):
                return
            if k == 9:                                   # TAB
                mode = "JOINT" if mode == "DRIVE" else "DRIVE"
                msg = f"{mode} keys."; continue
            if k == ord(" "):
                walking = not walking
                if walking and all_limp:
                    rearm()
                msg = "Walking." if walking else "Stopping..."; continue
            if k == ord("g"):
                if dirty:
                    msg = f"Unsaved changes to {gait} dropped. "
                else:
                    msg = ""
                switch_gait(ORDER[(ORDER.index(gait) + 1) % len(ORDER)])
                msg += f"Gait {gait}: saved baseline loaded."; continue
            if k == ord("p"):
                gaits[gait]["params"] = {kk: s[kk] for kk in SAVED_KEYS}
                gaits[gait]["offsets"] = dict(offsets)
                for leg in CAL:
                    CAL[leg]["knee_dir"] = kflip * CAL[leg].get("knee_dir", SIGN[leg]["knee"])
                kflip = 1
                save_all(gaits); dirty = False
                msg = f"Saved {gait} baseline + knee directions."; continue
            if k == ord("z"):
                for i in IDS:
                    robot.torque(i, False)
                all_limp = True; walking = False; gain = 0.0
                msg = "MOTORS OFF. SPACE re-arms and stands."; continue

            if mode == "DRIVE":
                if k == curses.KEY_UP:
                    s["period"] = clamp(s["period"] - (0.25 if s["period"] <= 3 else 0.5), *LIMITS["period"])
                elif k == curses.KEY_DOWN:
                    s["period"] = clamp(s["period"] + (0.25 if s["period"] < 3 else 0.5), *LIMITS["period"])
                elif k == curses.KEY_LEFT:
                    s["turn"] = clamp(round(s["turn"] - 0.25, 2), *LIMITS["turn"])
                elif k == curses.KEY_RIGHT:
                    s["turn"] = clamp(round(s["turn"] + 0.25, 2), *LIMITS["turn"])
                elif k == ord("c"):
                    s["turn"] = 0.0
                elif k == ord("b"):
                    s["dir"] = -s["dir"]; msg = "Backward." if s["dir"] < 0 else "Forward."
                elif k in (ord("]"), ord("[")):
                    s["stride"] = clamp(s["stride"] + (1 if k == ord("]") else -1), *LIMITS["stride"])
                elif k in (ord("="), ord("+"), ord("-")):
                    s["lift"] = clamp(s["lift"] + (-2 if k == ord("-") else 2), *LIMITS["lift"])
                elif k in (ord("w"), ord("s")):
                    s["bend"] = clamp(s["bend"] + (-2 if k == ord("w") else 2), *LIMITS["bend"])
                elif k in (ord("e"), ord("d"), ord("r"), ord("f")):
                    key = "front" if k in (ord("e"), ord("d")) else "rear"
                    s[key] = clamp(s[key] + (-2 if k in (ord("e"), ord("r")) else 2), *LIMITS[key])
                elif k == ord("0"):
                    switch_gait(gait); msg = f"{gait} saved baseline reloaded."; continue
                elif k == ord("h"):
                    hflip = -hflip; msg = "Hips flipped."
                elif k == ord("k"):
                    kflip = -kflip; msg = "All knees flipped (p saves)."
                elif k in (ord("1"), ord("2"), ord("3"), ord("4")):
                    leg = ("FR", "FL", "RR", "RL")[k - ord("1")]
                    CAL[leg]["knee_dir"] = -CAL[leg].get("knee_dir", SIGN[leg]["knee"])
                    msg = f"{leg} knee flipped (p saves)."
                else:
                    continue
                dirty = True
            else:                                        # JOINT mode
                if ord("1") <= k <= ord("8") and (k - ord("0")) in JOINTS:
                    sel = k - ord("0")
                elif k in (curses.KEY_UP, curses.KEY_DOWN):
                    sel = IDS[(IDS.index(sel) + (-1 if k == curses.KEY_UP else 1)) % len(IDS)]
                elif k in (curses.KEY_LEFT, curses.KEY_RIGHT, ord("["), ord("]"), ord(","), ord(".")):
                    step = {curses.KEY_LEFT: -10, curses.KEY_RIGHT: 10, ord("["): -1, ord("]"): 1,
                            ord(","): -40, ord("."): 40}[k]
                    offsets[sel] = clamp(offsets.get(sel, 0) + step, -OFF_MAX, OFF_MAX)
                    if sel in limp:
                        robot.torque(sel, True); limp.discard(sel)
                    dirty = True
                elif k == ord("o"):
                    offsets[sel] = 0; dirty = True
                elif k == ord("O"):
                    offsets = {}; dirty = True; msg = f"All {gait} offsets zeroed (p saves)."; continue
                elif k == ord("t"):
                    if sel in limp:                      # back on: keep where the hand left it
                        p = robot.pos(sel)
                        base = joint_targets(phase, cur, gain, kflip, hflip, gait, {})[sel]
                        if p is not None:
                            offsets[sel] = int(clamp(p - base, -OFF_MAX, OFF_MAX)); dirty = True
                        robot.torque(sel, True); limp.discard(sel)
                        msg = f"Joint {sel} on, offset {offsets.get(sel, 0):+d} (p saves)."
                    else:
                        robot.torque(sel, False); limp.add(sel)
                        msg = f"Joint {sel} OFF: pose it by hand, then t."
                    continue
                else:
                    continue
                leg, j = JOINTS[sel]
                msg = f"Joint {sel} {leg} {j}: offset {offsets.get(sel, 0):+d} ({offsets.get(sel, 0) / U:+.1f} deg)"

        # ---------- ease live values ----------
        for key, rate in (("stride", 8.0), ("lift", 15.0), ("bend", 10.0), ("turn", 1.5),
                          ("period", 4.0), ("front", 10.0), ("rear", 10.0)):
            cur[key] += clamp(s[key] - cur[key], -rate * DT, rate * DT)
        cur["dir"] = s["dir"]
        gain = clamp(gain + (DT / 0.6 if walking else -DT / 0.6), 0.0, 1.0)
        if gain == 0.0 and not walking and msg == "Stopping...":
            msg = "Standing."

        # ---------- drive servos ----------
        tg = joint_targets(phase, cur, gain, kflip, hflip, gait, offsets)
        if not all_limp:
            if gain > 0.0:
                phase = (phase + DT / cur["period"]) % 1.0
                tg = joint_targets(phase, cur, gain, kflip, hflip, gait, offsets)
            for i, v in tg.items():
                if i not in limp:
                    robot.move(i, v, DT * 1000 * 1.3)

        # ---------- reads: one position per loop, temps/volts every 3 s ----------
        rr = (rr + 1) % len(IDS)
        p = robot.pos(IDS[rr])
        if p is not None:
            pos[IDS[rr]] = p
        if time.time() - last_slow > 3.0:
            for i in IDS:
                temp[i] = robot.temp(i)
            volt = robot.volt() or volt
            last_slow = time.time()

        # ---------- screen ----------
        scr.erase()
        W = curses.COLS - 1
        state = ("LIMP" if all_limp else ("WALKING" if walking and gain > 0 else ("stopping" if gain > 0 else "standing")))
        scr.addstr(0, 0, f"Dumbo   {state}   gait {gait.upper()}{' *unsaved' if dirty else ''}   keys: {mode}"[:W], curses.A_BOLD)
        vt = f"{volt:.2f} V" if volt else "? V"
        hot = max([t for t in temp.values() if t is not None], default=None)
        warn = "   LOW BATTERY" if volt and volt < 10.6 else ""
        scr.addstr(1, 0, f"battery {vt}   hottest {hot if hot is not None else '?'} C{warn}"[:W])
        ttxt = "straight" if abs(s["turn"]) < 1e-6 else (f"left {-s['turn']:.2f}" if s["turn"] < 0 else f"right {s['turn']:.2f}")
        rows = [
            f"speed {s['period']:.2f} s/cycle   turn {ttxt:<11} {'FORWARD' if s['dir'] > 0 else 'BACKWARD'}",
            f"stride +-{s['stride']:.0f}   lift {s['lift']:.0f}   height(bend) {s['bend']:.0f}   front {s['front']:+.0f}   rear {s['rear']:+.0f}  (deg)",
            f"knees {'flipped' if kflip < 0 else 'normal'}   hips {'flipped' if hflip < 0 else 'normal'}",
        ]
        for n, line in enumerate(rows, start=2):
            scr.addstr(n, 0, line[:W])
        scr.addstr(6, 0, "   ID  joint      offset (deg)    pos  target  motor temp"[:W])
        for n, i in enumerate(IDS, start=7):
            leg, j = JOINTS[i]
            o = offsets.get(i, 0)
            pt = f"{pos[i]:4d}" if pos[i] is not None else "  --"
            mt = "OFF" if (i in limp or all_limp) else " on"
            tt = f"{temp[i]:3d}C" if temp[i] is not None else "  ? "
            stall = "  STALL?" if (pos[i] is not None and i not in limp and not all_limp and gain == 0 and abs(pos[i] - tg[i]) > 30) else ""
            line = f"{'>' if (i == sel and mode == 'JOINT') else ' '} {i:2d}  {leg} {j:<6} {o:+5d} ({o / U:+5.1f})   {pt}  {int(tg[i]):4d}    {mt} {tt}{stall}"
            scr.addstr(n, 0, line[:W], curses.A_REVERSE if (i == sel and mode == "JOINT") else curses.A_NORMAL)
        if mode == "DRIVE":
            h1 = "DRIVE: up/dn speed  lt/rt turn  c straight  b back  ][ stride  =- lift  ws height  ed front  rf rear"
            h2 = "0 reload baseline  h hips  k knees  1-4 one knee  |  TAB joints  SPACE walk  g gait  p SAVE  z OFF  q quit"
        else:
            h1 = "JOINT: 1-8/up/dn pick  lt/rt +-10  [] +-1  ,. +-40  o zero  O zero all  t motor off/on (pose by hand)"
            h2 = "TAB drive  SPACE walk  g gait  p SAVE baseline  z OFF  q quit"
        scr.addstr(16, 0, h1[:W])
        scr.addstr(17, 0, h2[:W])
        scr.addstr(19, 0, msg[:W])
        scr.refresh()

        time.sleep(max(0.0, DT - (time.time() - t_loop)))


def main():
    robot = Robot()
    try:
        curses.wrapper(run, robot)
    finally:
        try:
            for i in IDS:
                robot.torque(i, True)
            g = load_gaits()["crawl"]
            tg = joint_targets(0.0, dict(g["params"], turn=0.0, dir=1), 0.0, 1, 1, "crawl", g["offsets"])
            for i, v in tg.items():
                robot.move(i, v, 1200)
            time.sleep(0.3)
        finally:
            robot.ser.close()
        print("quit: standing, holding. Baselines are in dumbo_gaits.json.")


if __name__ == "__main__":
    main()

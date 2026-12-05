#!/usr/bin/env python3
"""Dumbo: drive it. Walking with live speed, stride, turning and height controls.

    cd ~/dumbo && python3 drive.py

Starts by standing up and HOLDING (not walking). Press SPACE to walk.
Uses the straight positions, knee directions and front/rear trims in dumbo_calib.json.

Keys
  SPACE          walk / stop (stopping eases the stride to zero, then stands)
  up / down      faster / slower
  left / right   turn left / right  (center = straight)
  c              straight ahead (turn 0)
  b              forward / backward
  ] / [          longer / shorter stride
  = / -          higher / lower foot lift
  w / s          stand taller / crouch lower
  g              gait: crawl -> trot -> sync
  0              reset speed, stride, lift, height, turn to defaults
  h              flip hip direction (if forward walks backward)
  k              flip ALL knees;  1-4 flip one knee (1 FR, 2 FL, 3 RR, 4 RL)
  p              save knee directions to dumbo_calib.json
  z              EMERGENCY: all motors off (robot goes limp). Any walk key re-arms.
  q              quit: stands straight and holds
"""
import curses, json, math, os, time
import serial
from servo import find_port, send, query, le16, BAUD

HERE = os.path.dirname(os.path.abspath(__file__))
CALF = os.path.join(HERE, "dumbo_calib.json")
CAL = json.load(open(CALF))
U = 1000 / 240.0                       # servo units per degree
DT = 0.03                              # control loop period, s
MOVE, VOLT_READ, TEMP_READ, LOAD = 1, 27, 26, 31

# direction signs from the mounting (same as walk.py / stand.py)
SIGN = {"FL": dict(hip=+1, knee=+1), "RL": dict(hip=+1, knee=-1),
        "FR": dict(hip=-1, knee=-1), "RR": dict(hip=-1, knee=+1)}
LEFT = ("FL", "RL")
GAITS = {"crawl": ({"FL": 0.0, "RR": 0.25, "FR": 0.5, "RL": 0.75}, 0.25),   # (phase offsets, swing fraction)
         "trot":  ({"FL": 0.0, "RR": 0.0, "FR": 0.5, "RL": 0.5}, 0.5),
         "sync":  ({"FL": 0.0, "RR": 0.0, "FR": 0.0, "RL": 0.0}, 0.5)}
DEFAULTS = dict(period=4.0, stride=3.0, lift=8.0, bend=8.0, turn=0.0)
LIMITS = dict(period=(0.8, 10.0), stride=(1.0, 25.0), lift=(3.0, 35.0), bend=(0.0, 40.0), turn=(-1.0, 1.0))


def clamp(v, lo, hi):
    return max(lo, min(hi, v))


class Robot:
    def __init__(self):
        self.ser = serial.Serial(find_port(), BAUD, timeout=0.02)
        time.sleep(0.1)

    def move(self, sid, pos, ms):
        send(self.ser, sid, MOVE, le16(int(round(clamp(pos, 0, 1000)))) + le16(int(ms)))

    def torque(self, on):
        for c in CAL.values():
            for sid in (c["hip_id"], c["crank_id"]):
                send(self.ser, sid, LOAD, [1 if on else 0])

    def volt(self):
        r = query(self.ser, CAL["FR"]["hip_id"], VOLT_READ, 2)
        return (r[0] | r[1] << 8) / 1000 if r and len(r) >= 2 else None

    def max_temp(self):
        ts = []
        for c in CAL.values():
            for sid in (c["hip_id"], c["crank_id"]):
                r = query(self.ser, sid, TEMP_READ, 1)
                if r:
                    ts.append(r[0])
        return max(ts) if ts else None


def leg_targets(phase, s, gain, kflip, hflip, gait):
    """Servo targets for every leg. gain 0..1 scales stride + lift (0 = standing still)."""
    offs, duty = GAITS[gait]
    out = {}
    for leg, c in CAL.items():
        side = (1 + s["turn"]) if leg in LEFT else (1 - s["turn"])     # turn<0 = left: right legs step longer
        amp = s["stride"] * side * s["dir"] * gain
        p = (phase - offs[leg]) % 1.0
        if p < duty:                                   # swing: lift and bring the foot forward
            x = p / duty
            hip = -amp * math.cos(math.pi * x)
            lift = s["lift"] * gain * math.sin(math.pi * x)
        else:                                          # stance: foot down, hip slides back
            x = (p - duty) / (1 - duty)
            hip = amp * (1 - 2 * x)
            lift = 0.0
        knee = max(0.0, s["bend"] + c.get("trim_bend", 0.0)) + lift
        sg = SIGN[leg]
        h = c["hip_straight"] + hflip * sg["hip"] * hip * U
        k = c["crank_straight"] + kflip * c.get("knee_dir", sg["knee"]) * knee * U
        h = clamp(h, c["hip_straight"] - 30 * U, c["hip_straight"] + 30 * U)      # never past +-30 deg
        k = clamp(k, c["crank_straight"] - 60 * U, c["crank_straight"] + 60 * U)
        out[leg] = (h, k)
    return out


def send_pose(robot, targets, ms):
    for leg, (h, k) in targets.items():
        robot.move(CAL[leg]["hip_id"], h, ms)
        robot.move(CAL[leg]["crank_id"], k, ms)


def run(scr, robot):
    curses.curs_set(0)
    scr.keypad(True)
    scr.nodelay(True)

    s = dict(DEFAULTS, dir=1)           # targets the user sets
    cur = dict(s)                       # values actually used, eased toward s
    gait, kflip, hflip = "crawl", 1, 1
    walking, limp = False, False
    gain, phase = 0.0, 0.0
    volt, temp, last_read = robot.volt(), None, 0.0
    msg = "Standing. SPACE to walk. Hold it up / give it room the first time."

    send_pose(robot, leg_targets(0.0, cur, 0.0, kflip, hflip, gait), 2500)   # stand up slowly
    time.sleep(2.6)

    while True:
        t_loop = time.time()

        # ---- keys (handle everything queued) ----
        while True:
            k = scr.getch()
            if k == -1:
                break
            arm = False
            if k == ord("q"):
                return
            elif k == ord(" "):
                walking = not walking; arm = walking
                msg = "Walking." if walking else "Stopping..."
            elif k == curses.KEY_UP:
                s["period"] = clamp(s["period"] - (0.25 if s["period"] <= 3 else 0.5), *LIMITS["period"]); arm = True
            elif k == curses.KEY_DOWN:
                s["period"] = clamp(s["period"] + (0.25 if s["period"] < 3 else 0.5), *LIMITS["period"]); arm = True
            elif k == curses.KEY_LEFT:
                s["turn"] = clamp(round(s["turn"] - 0.25, 2), *LIMITS["turn"]); arm = True
            elif k == curses.KEY_RIGHT:
                s["turn"] = clamp(round(s["turn"] + 0.25, 2), *LIMITS["turn"]); arm = True
            elif k == ord("c"):
                s["turn"] = 0.0
            elif k == ord("b"):
                s["dir"] = -s["dir"]; msg = "Backward." if s["dir"] < 0 else "Forward."
            elif k == ord("]"):
                s["stride"] = clamp(s["stride"] + 1, *LIMITS["stride"])
            elif k == ord("["):
                s["stride"] = clamp(s["stride"] - 1, *LIMITS["stride"])
            elif k in (ord("="), ord("+")):
                s["lift"] = clamp(s["lift"] + 2, *LIMITS["lift"])
            elif k == ord("-"):
                s["lift"] = clamp(s["lift"] - 2, *LIMITS["lift"])
            elif k == ord("w"):
                s["bend"] = clamp(s["bend"] - 2, *LIMITS["bend"])
            elif k == ord("s"):
                s["bend"] = clamp(s["bend"] + 2, *LIMITS["bend"])
            elif k == ord("g"):
                gait = {"crawl": "trot", "trot": "sync", "sync": "crawl"}[gait]; msg = f"Gait: {gait}."
            elif k == ord("0"):
                s.update(DEFAULTS); msg = "Defaults restored."
            elif k == ord("h"):
                hflip = -hflip; msg = "Hip direction flipped."
            elif k == ord("k"):
                kflip = -kflip; msg = "All knees flipped (p to save)."
            elif k in (ord("1"), ord("2"), ord("3"), ord("4")):
                leg = ("FR", "FL", "RR", "RL")[k - ord("1")]
                CAL[leg]["knee_dir"] = -CAL[leg].get("knee_dir", SIGN[leg]["knee"])
                msg = f"{leg} knee flipped (p to save)."
            elif k == ord("p"):
                for leg in CAL:
                    CAL[leg]["knee_dir"] = kflip * CAL[leg].get("knee_dir", SIGN[leg]["knee"])
                kflip = 1
                json.dump(CAL, open(CALF, "w"), indent=1); msg = "Knee directions saved."
            elif k == ord("z"):
                robot.torque(False); limp = True; walking = False; gain = 0.0
                msg = "MOTORS OFF. SPACE (or any move key) re-arms and stands."
            if arm and limp:
                robot.torque(True); limp = False
                send_pose(robot, leg_targets(phase, cur, 0.0, kflip, hflip, gait), 1500)
                time.sleep(1.5)

        # ---- ease the live values toward the targets (no jumps) ----
        for key, rate in (("stride", 8.0), ("lift", 15.0), ("bend", 10.0), ("turn", 1.5), ("period", 4.0)):
            d = s[key] - cur[key]
            cur[key] += clamp(d, -rate * DT, rate * DT)
        cur["dir"] = s["dir"]
        gain = clamp(gain + (DT / 0.6 if walking else -DT / 0.6), 0.0, 1.0)   # ~0.6 s to start / stop
        if gain == 0.0 and not walking and msg == "Stopping...":
            msg = "Standing. SPACE to walk."

        # ---- drive the servos ----
        if not limp:
            if gain > 0.0:
                phase = (phase + DT / cur["period"]) % 1.0
            send_pose(robot, leg_targets(phase, cur, gain, kflip, hflip, gait), DT * 1000 * 1.3)

        # ---- slow reads (battery, temperature) ----
        if time.time() - last_read > 3.0:
            volt = robot.volt() or volt
            temp = robot.max_temp()
            last_read = time.time()

        # ---- screen ----
        scr.erase()
        state = "LIMP (motors off)" if limp else ("WALKING" if gain > 0 and walking else ("stopping" if gain > 0 else "standing"))
        scr.addstr(0, 0, f"Dumbo drive   {state}", curses.A_BOLD)
        vtxt = f"{volt:.2f} V" if volt else "? V"
        warn = "   LOW BATTERY - charge soon" if volt and volt < 10.6 else ""
        scr.addstr(1, 0, f"battery {vtxt}   hottest servo {temp if temp is not None else '?'} C{warn}")
        turn = s["turn"]
        ttxt = "straight" if abs(turn) < 1e-6 else (f"left {abs(turn):.2f}" if turn < 0 else f"right {turn:.2f}")
        lines = [
            f"gait      {gait:<8} direction {'FORWARD' if s['dir'] > 0 else 'BACKWARD'}",
            f"speed     {s['period']:4.2f} s per cycle  ({1 / s['period']:.2f} cycles/s)      up/down",
            f"turn      {ttxt:<14}                           left/right, c",
            f"stride    +-{s['stride']:4.1f} deg hip                          [ ]",
            f"lift      {s['lift']:4.1f} deg knee                          - =",
            f"height    {s['bend']:4.1f} deg knee bend (less = taller)    w s",
            f"knees     {'flipped' if kflip < 0 else 'normal '}   hips {'flipped' if hflip < 0 else 'normal'}",
        ]
        for i, line in enumerate(lines, start=3):
            scr.addstr(i, 0, line[:curses.COLS - 1])
        scr.addstr(11, 0, "SPACE walk/stop  b fwd/back  g gait  0 defaults  h k 1-4 p directions  z MOTORS OFF  q quit"[:curses.COLS - 1])
        scr.addstr(13, 0, msg[:curses.COLS - 1])
        scr.refresh()

        time.sleep(max(0.0, DT - (time.time() - t_loop)))


def main():
    robot = Robot()
    try:
        curses.wrapper(run, robot)
    finally:
        try:
            robot.torque(True)
            send_pose(robot, leg_targets(0.0, dict(DEFAULTS, dir=1), 0.0, 1, 1, "crawl"), 1200)
            time.sleep(0.3)
        finally:
            robot.ser.close()
        print("quit: standing, holding.")


if __name__ == "__main__":
    main()

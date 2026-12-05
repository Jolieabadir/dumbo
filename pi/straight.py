#!/usr/bin/env python3
"""Straighten Dumbo's legs from wherever they are now, then save that as "straight".

    python3 straight.py         move the legs with keys (starts from the current position, nothing jumps)
    python3 straight.py save    save the cranks' current positions as crank_straight in dumbo_calib.json

Keys:  w  straighten (2.4 deg per press)    s  bend back    W / S  same but 0.5 deg
       0  all four legs (default)   1 FR   2 FL   3 RR   4 RL  (move just that leg)      q  quit, legs hold
If w folds the legs more instead of straightening them, use s: the direction comes from the old calibration.
"""
import curses, json, os, shutil, sys, time
import serial
from servo import find_port, send, query, le16, s16, BAUD

HERE = os.path.dirname(os.path.abspath(__file__))
CALF = os.path.join(HERE, "dumbo_calib.json")
CAL = json.load(open(CALF))
MOVE, POS_READ = 1, 28
KNEE = {"FL": +1, "RL": -1, "FR": -1, "RR": +1}          # direction that BENDS the knee (same as dumbo.py)
LEGS = ["FR", "FL", "RR", "RL"]

def read(ser, sid):
    for _ in range(5):
        r = query(ser, sid, POS_READ, 2)
        if r is not None and len(r) >= 2:
            return s16(r)
    sys.exit(f"Servo {sid} did not answer. Is servo power on?")

def main(scr, ser):
    scr.nodelay(False)
    pos = {leg: read(ser, CAL[leg]["crank_id"]) for leg in LEGS}
    start, sel = dict(pos), None
    while True:
        scr.erase()
        scr.addstr(0, 0, "w straighten   s bend back   (W/S fine)   0 all legs   1 FR  2 FL  3 RR  4 RL   q quit")
        scr.addstr(2, 0, "moving: " + (sel or "ALL four legs"))
        for n, leg in enumerate(LEGS):
            scr.addstr(4 + n, 0, f"{leg} crank (servo {CAL[leg]['crank_id']}): {pos[leg]:4d}   moved {pos[leg] - start[leg]:+d} from start")
        scr.addstr(9, 0, "When all four legs are straight: q, then  python3 straight.py save")
        scr.refresh()
        ch = chr(scr.getch() & 0xFF)
        if ch == "q":
            return
        if ch in "01234":
            sel = None if ch == "0" else LEGS[int(ch) - 1]
        if ch in "wsWS":
            step = (10 if ch in "ws" else 2) * (-1 if ch in "wW" else 1)      # w = opposite of the bend direction
            for leg in ([sel] if sel else LEGS):
                pos[leg] = max(0, min(1000, pos[leg] + CAL[leg].get("knee_dir", KNEE[leg]) * step))
                send(ser, CAL[leg]["crank_id"], MOVE, le16(pos[leg]) + le16(300))
                time.sleep(0.01)

if __name__ == "__main__":
    ser = serial.Serial(find_port(), BAUD, timeout=0.02)
    time.sleep(0.1)
    if sys.argv[1:] == ["save"]:
        shutil.copy(CALF, os.path.join(HERE, "dumbo_calib.before_straight.json"))
        for leg in LEGS:
            new = read(ser, CAL[leg]["crank_id"])
            print(f"{leg} crank_straight {CAL[leg]['crank_straight']} -> {new}")
            CAL[leg]["crank_straight"] = new
        json.dump(CAL, open(CALF, "w"), indent=1)
        print("Saved. Old file kept as dumbo_calib.before_straight.json")
    else:
        curses.wrapper(main, ser)

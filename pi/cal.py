#!/usr/bin/env python3
"""Dumbo joint control + calibration.

    cd ~/dumbo && python3 cal.py

Joints use the real wiring from dumbo_calib.json (1/2 FR, 3/4 FL, 5/6 RR, 7/8 RL).
"Straight" positions are saved to dumbo_calib.json, which walk.py and stand.py read.

Keys
  1-8 or up/down   pick a joint
  left / right     move -10 / +10   (2.4 deg)
  [ / ]            move -1 / +1     (0.24 deg, fine)
  , / .            move -40 / +40   (9.6 deg, big)
  g                this joint -> its saved straight position
  x                ALL joints -> straight
  ENTER            save this joint's current position as straight
  t                motor off/on for this joint (off = pose it by hand, then ENTER)
  T / L            ALL motors off / ALL motors on
  q                quit (motors keep their current state)

If a joint stops short (stall protection cut its motor), any move key turns
the motor back on and re-sends the target. "STALL?" means it is far from target.
"""
import curses, json, os, shutil, time
import serial
from servo import find_port, send, query, le16, s16, BAUD

MOVE, TEMP_READ, VOLT_READ, POS_READ, LOAD = 1, 26, 27, 28, 31
DEG = 0.24
HERE = os.path.dirname(os.path.abspath(__file__))
CALF = os.path.join(HERE, "dumbo_calib.json")
CAL = json.load(open(CALF))

JOINTS = {}                                   # id -> (leg, "hip"/"crank")
for leg, c in CAL.items():
    JOINTS[c["hip_id"]] = (leg, "hip")
    JOINTS[c["crank_id"]] = (leg, "crank")
IDS = sorted(JOINTS)


class Bus:
    def __init__(self):
        self.ser = serial.Serial(find_port(), BAUD, timeout=0.02)
        time.sleep(0.1)

    def move(self, sid, pos, ms=200):
        send(self.ser, sid, LOAD, [1])        # re-arm in case stall protection cut it
        send(self.ser, sid, MOVE, le16(max(0, min(1000, int(pos)))) + le16(int(ms)))

    def torque(self, sid, on):
        send(self.ser, sid, LOAD, [1 if on else 0])

    def pos(self, sid):
        r = query(self.ser, sid, POS_READ, 2)
        return None if r is None or len(r) < 2 else s16(r)

    def temp(self, sid):
        r = query(self.ser, sid, TEMP_READ, 1)
        return r[0] if r else None

    def volt(self, sid):
        r = query(self.ser, sid, VOLT_READ, 2)
        return (r[0] | r[1] << 8) / 1000 if r and len(r) >= 2 else None


def straight(sid):
    leg, j = JOINTS[sid]
    return CAL[leg][j + "_straight"]


def save_straight(sid, value):
    leg, j = JOINTS[sid]
    bak = CALF + ".bak"
    if not os.path.exists(bak):
        shutil.copy(CALF, bak)                # one-time backup of the original
    CAL[leg][j + "_straight"] = int(value)
    json.dump(CAL, open(CALF, "w"), indent=1)


def run(scr, bus):
    curses.curs_set(0)
    scr.keypad(True)
    scr.timeout(250)

    pos = {i: bus.pos(i) for i in IDS}
    target = {i: None for i in IDS}           # None = not commanded this session
    motor = {i: None for i in IDS}            # None = unknown until we set it
    temp = {i: None for i in IDS}
    sel = IDS[0]
    volt = bus.volt(IDS[0])
    msg = "Robot on a box. Pick a joint, move with the arrows, ENTER saves straight."
    tick = 0

    def nudge(step):
        base = target[sel] if target[sel] is not None else (pos[sel] if pos[sel] is not None else straight(sel))
        target[sel] = max(0, min(1000, base + step))
        bus.move(sel, target[sel])
        motor[sel] = True

    while True:
        for i in IDS:
            p = bus.pos(i)
            if p is not None:
                pos[i] = p
        if tick % 8 == 0:                      # temps and voltage every ~2 s
            for i in IDS:
                temp[i] = bus.temp(i)
            volt = bus.volt(IDS[0]) or volt
        tick += 1

        scr.erase()
        scr.addstr(0, 0, "Dumbo joints", curses.A_BOLD)
        scr.addstr(0, 16, f"battery {volt:.2f} V" if volt else "battery ? V")
        scr.addstr(2, 0, "   ID  joint        pos  straight  from straight   target  motor  temp")
        for row, i in enumerate(IDS, start=3):
            leg, j = JOINTS[i]
            p, st, t = pos[i], straight(i), target[i]
            ptxt = f"{p:4d}" if p is not None else "  --"
            dtxt = f"{(p - st) * DEG:+7.1f} deg" if p is not None else "      --  "
            ttxt = f"{t:4d}" if t is not None else "   -"
            mtxt = {True: " on", False: "OFF", None: "  ?"}[motor[i]]
            ctxt = f"{temp[i]:3d}C" if temp[i] is not None else "  ? "
            flag = "  STALL?" if (t is not None and p is not None and motor[i] and abs(p - t) > 25) else ""
            line = (f"{'>' if i == sel else ' '} {i:2d}  {leg} {j:<6}  {ptxt}    {st:4d}    {dtxt}     "
                    f"{ttxt}   {mtxt}  {ctxt}{flag}")
            scr.addstr(row, 0, line[:curses.COLS - 1], curses.A_REVERSE if i == sel else curses.A_NORMAL)
        help1 = "1-8/up/down pick   left/right +-10   [ ] +-1   , . +-40   g straight   x ALL straight"
        help2 = "ENTER save straight   t motor off/on   T all off   L all on   q quit"
        scr.addstr(12, 0, help1[:curses.COLS - 1])
        scr.addstr(13, 0, help2[:curses.COLS - 1])
        scr.addstr(15, 0, msg[:curses.COLS - 1])
        scr.refresh()

        k = scr.getch()
        if k == -1:
            continue
        leg, j = JOINTS[sel]

        if ord("1") <= k <= ord("8") and (k - ord("0")) in JOINTS:
            sel = k - ord("0"); leg, j = JOINTS[sel]
            msg = f"Selected {sel}: {leg} {j}."
        elif k in (curses.KEY_UP, curses.KEY_DOWN):
            idx = IDS.index(sel) + (-1 if k == curses.KEY_UP else 1)
            sel = IDS[idx % len(IDS)]; leg, j = JOINTS[sel]
            msg = f"Selected {sel}: {leg} {j}."
        elif k in (curses.KEY_LEFT, curses.KEY_RIGHT):
            nudge(-10 if k == curses.KEY_LEFT else 10); msg = f"{leg} {j} -> {target[sel]}"
        elif k in (ord("["), ord("]")):
            nudge(-1 if k == ord("[") else 1); msg = f"{leg} {j} -> {target[sel]}"
        elif k in (ord(","), ord(".")):
            nudge(-40 if k == ord(",") else 40); msg = f"{leg} {j} -> {target[sel]}"
        elif k == ord("g"):
            target[sel] = straight(sel); bus.move(sel, target[sel], 600); motor[sel] = True
            msg = f"{leg} {j} -> straight ({target[sel]})."
        elif k == ord("x"):
            for i in IDS:
                target[i] = straight(i); bus.move(i, target[i], 1200); motor[i] = True
            msg = "All joints -> straight."
        elif k in (10, 13, curses.KEY_ENTER):
            p = bus.pos(sel)
            if p is None:
                msg = f"Couldn't read {leg} {j}; not saved."
            else:
                save_straight(sel, p); target[sel] = p
                msg = f"Saved {leg} {j} straight = {p} (dumbo_calib.json)."
        elif k == ord("t"):
            on = not bool(motor[sel])
            bus.torque(sel, on); motor[sel] = on
            if on:
                p = bus.pos(sel)
                if p is not None:
                    target[sel] = p; bus.move(sel, p, 100)   # hold where it is now
            else:
                target[sel] = None
            msg = f"{leg} {j} motor {'on (holding here)' if on else 'OFF - move it by hand, ENTER to save'}."
        elif k == ord("T"):
            for i in IDS:
                bus.torque(i, False); motor[i] = False; target[i] = None
            msg = "All motors OFF."
        elif k == ord("L"):
            for i in IDS:
                p = bus.pos(i)
                if p is not None:
                    target[i] = p; bus.move(i, p, 100); motor[i] = True
            msg = "All motors on, holding where they are."
        elif k == ord("q"):
            break


def main():
    bus = Bus()
    try:
        curses.wrapper(run, bus)
    finally:
        bus.ser.close()
        print("quit. Straight positions are in dumbo_calib.json (original backed up as .bak).")


if __name__ == "__main__":
    main()

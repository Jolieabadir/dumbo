#!/usr/bin/env python3
"""Dumbo health check.

    python3 health.py            one full check, prints PASS / WARN / FAIL per item
    python3 health.py --move     also wiggles every joint 5 deg and checks it follows (robot on a box!)
    python3 health.py --watch    repeat the passive checks every 10 s (Ctrl+C to stop)

Every run is appended to health_log.csv next to this file.
"""
import csv, json, os, subprocess, sys, time
import serial
from servo import find_port, send, query, le16, s16, BAUD

HERE = os.path.dirname(os.path.abspath(__file__))
CAL = json.load(open(os.path.join(HERE, "dumbo_calib.json")))
LOG = os.path.join(HERE, "health_log.csv")
MOVE, TEMP_READ, VOLT_READ, POS_READ, LOAD = 1, 26, 27, 28, 31
U = 1000 / 240.0
VOLT_WARN, VOLT_FAIL = 10.6, 10.0          # 3S LiPo: 3.53 / 3.33 V per cell
TEMP_WARN, TEMP_FAIL = 55, 65              # deg C, servo case sensor
JOINTS = {}
for leg, c in CAL.items():
    JOINTS[c["hip_id"]] = (leg, "hip", c["hip_straight"])
    JOINTS[c["crank_id"]] = (leg, "knee", c["crank_straight"])
IDS = sorted(JOINTS)


def pi_throttled():
    try:
        out = subprocess.run(["vcgencmd", "get_throttled"], capture_output=True, text=True, timeout=2).stdout
        return int(out.strip().split("=")[1], 16)
    except Exception:
        return None


def check(ser, move=False):
    results = []                                # (item, status, detail)
    v = query(ser, IDS[0], VOLT_READ, 2)
    volt = (v[0] | v[1] << 8) / 1000 if v and len(v) >= 2 else None
    if volt is None:
        results.append(("battery", "FAIL", "no reply from servo bus"))
    else:
        st = "FAIL" if volt < VOLT_FAIL else "WARN" if volt < VOLT_WARN else "PASS"
        results.append(("battery", st, f"{volt:.2f} V"))

    th = pi_throttled()
    if th is not None:
        st = "PASS" if th == 0 else ("FAIL" if th & 0x5 else "WARN")
        why = "ok" if th == 0 else ("under-voltage now" if th & 0x1 else "under-voltage earlier" if th & 0x10000 else f"0x{th:x}")
        results.append(("pi power", st, why))

    for i in IDS:
        leg, j, straight = JOINTS[i]
        p = query(ser, i, POS_READ, 2)
        t = query(ser, i, TEMP_READ, 1)
        if p is None:
            results.append((f"{i} {leg} {j}", "FAIL", "not responding (cable / ID?)"))
            continue
        pos, temp = s16(p), (t[0] if t else None)
        st = "PASS"
        note = [f"pos {pos} ({(pos - straight) / U:+.0f} deg from straight)"]
        if temp is not None:
            note.append(f"{temp} C")
            if temp >= TEMP_FAIL:
                st = "FAIL"
            elif temp >= TEMP_WARN:
                st = "WARN"
        if not 0 <= pos <= 1000:
            st = "FAIL"; note.append("position out of range")
        if move:
            send(ser, i, LOAD, [1])
            tgt = max(0, min(1000, int(pos + 5 * U)))
            send(ser, i, MOVE, le16(tgt) + le16(300)); time.sleep(0.5)
            p2 = query(ser, i, POS_READ, 2)
            send(ser, i, MOVE, le16(pos) + le16(300)); time.sleep(0.4)
            err = abs(s16(p2) - tgt) if p2 else None
            if err is None or err > 12:
                st = "FAIL"; note.append(f"did not follow a 5 deg move (error {err})")
            else:
                note.append(f"follows ok (error {err / U:.1f} deg)")
        results.append((f"{i} {leg} {j}", st, ", ".join(note)))
    return results


def report(results):
    worst = "PASS"
    for item, st, detail in results:
        print(f"  {st:<4}  {item:<14} {detail}")
        if st == "FAIL" or (st == "WARN" and worst == "PASS"):
            worst = st
    print(f"  ==> overall {worst}")
    new = not os.path.exists(LOG)
    with open(LOG, "a", newline="") as f:
        w = csv.writer(f)
        if new:
            w.writerow(["time", "item", "status", "detail"])
        stamp = time.strftime("%Y-%m-%d %H:%M:%S")
        for r in results:
            w.writerow([stamp, *r])
    return worst


def main():
    ser = serial.Serial(find_port(), BAUD, timeout=0.02); time.sleep(0.1)
    try:
        if "--watch" in sys.argv:
            while True:
                print(time.strftime("%H:%M:%S"))
                report(check(ser))
                time.sleep(10)
        else:
            worst = report(check(ser, move="--move" in sys.argv))
            sys.exit(0 if worst != "FAIL" else 1)
    except KeyboardInterrupt:
        pass
    finally:
        ser.close()


if __name__ == "__main__":
    main()

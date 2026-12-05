#!/usr/bin/env python3
"""Dumbo safe shutdown.

    python3 shutdown.py              sit down slowly, then all motors off
    python3 shutdown.py --poweroff   same, then shut the Pi down (wait for the green light to stop,
                                     then unplug the Pi battery and flip the servo switch OFF)

Steps: 1) hips to straight, 2) knees bend slowly so the body settles onto the casters/floor,
3) torque off on all 8 servos, 4) battery voltage logged, 5) optional Pi poweroff.
"""
import json, os, subprocess, sys, time
import serial
from servo import find_port, send, query, le16, BAUD

HERE = os.path.dirname(os.path.abspath(__file__))
CAL = json.load(open(os.path.join(HERE, "dumbo_calib.json")))
MOVE, VOLT_READ, LOAD = 1, 27, 31
U = 1000 / 240.0
SIGN_KNEE = {"FL": +1, "RL": -1, "FR": -1, "RR": +1}
SIT_BEND = 30.0                                  # deg of knee bend for the resting pose


def move(ser, sid, pos, ms):
    send(ser, sid, MOVE, le16(max(0, min(1000, int(round(pos))))) + le16(int(ms)))


def main():
    ser = serial.Serial(find_port(), BAUD, timeout=0.02); time.sleep(0.1)
    print("1/4 hips to straight")
    for c in CAL.values():
        send(ser, c["hip_id"], LOAD, [1]); send(ser, c["crank_id"], LOAD, [1])
        move(ser, c["hip_id"], c["hip_straight"], 1500)
    time.sleep(1.6)
    print("2/4 sitting down")
    for leg, c in CAL.items():
        d = c.get("knee_dir", SIGN_KNEE[leg])
        move(ser, c["crank_id"], c["crank_straight"] + d * SIT_BEND * U, 3000)
    time.sleep(3.2)
    print("3/4 motors off")
    for c in CAL.values():
        send(ser, c["hip_id"], LOAD, [0]); send(ser, c["crank_id"], LOAD, [0])
    v = query(ser, CAL["FR"]["hip_id"], VOLT_READ, 2)
    volt = (v[0] | v[1] << 8) / 1000 if v and len(v) >= 2 else None
    print(f"4/4 battery at shutdown: {volt:.2f} V" if volt else "4/4 battery: no reading")
    with open(os.path.join(HERE, "health_log.csv"), "a") as f:
        f.write(f"{time.strftime('%Y-%m-%d %H:%M:%S')},shutdown,INFO,battery {volt} V\n")
    ser.close()
    if "--poweroff" in sys.argv:
        print("Pi shutting down. Unplug batteries when the green light stops.")
        subprocess.run(["sudo", "shutdown", "-h", "now"])
    else:
        print("Done. Robot is resting with motors off.")


if __name__ == "__main__":
    main()

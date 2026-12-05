#!/usr/bin/env python3
"""Tiny Hiwonder bus-servo tool (HTD-35H / LX-16A protocol) via BusLinker USB.

usage:
  python3 servo.py scan                 # find connected servo IDs
  python3 servo.py id OLD NEW           # change a servo's ID (only ONE servo plugged in!)
  python3 servo.py move ID POS [MS]     # POS 0..1000 (= 0..240 deg), MS = travel time
  python3 servo.py sweep ID [LO] [HI]   # go back and forth until Ctrl-C
  python3 servo.py pos ID               # read current position
  python3 servo.py off ID               # unload (motor free, you can turn it by hand)
"""
import sys, time, glob
try:
    import serial
except ImportError:
    sys.exit("run:  pip3 install pyserial")


class ServoDisconnected(Exception):
    """A servo stopped answering on the bus (cable unplugged, no power, wrong ID)."""


def port():
    for pat in ("/dev/cu.wchusbserial*", "/dev/cu.usbserial*", "/dev/cu.SLAB*", "/dev/ttyUSB*"):
        p = glob.glob(pat)
        if p:
            return p[0]
    sys.exit("BusLinker not found - is USB plugged in and the board powered?")


def pkt(ser, sid, cmd, params=b""):
    body = bytes([sid, len(params) + 3, cmd]) + params
    chk = (~sum(body)) & 0xFF
    ser.reset_input_buffer()
    ser.write(b"\x55\x55" + body + bytes([chk]))


def read(ser, sid, cmd):
    pkt(ser, sid, cmd)
    time.sleep(0.03)
    r = ser.read(32)
    i = r.find(b"\x55\x55")
    if i < 0 or len(r) < i + 6:
        return None
    n = r[i + 3]
    return r[i + 5 : i + 2 + n]


def ping(ser, sid):
    """Exception handling: raise ServoDisconnected if `sid` does not answer an ID-read."""
    if read(ser, sid, 14) is None:
        raise ServoDisconnected(f"servo {sid} did not answer")


def move(ser, sid, pos, ms=500):
    ping(ser, sid)  # never command a motor that is not on the bus
    pos = max(0, min(1000, int(pos)))
    ms = max(0, min(30000, int(ms)))
    pkt(ser, sid, 1, bytes([pos & 0xFF, pos >> 8, ms & 0xFF, ms >> 8]))


def main(a):
    if not a:
        sys.exit(__doc__)
    ser = serial.Serial(port(), 115200, timeout=0.05)
    c = a[0]
    if c == "scan":
        found = [sid for sid in range(0, 254) if read(ser, sid, 14) is not None]
        print("found servo IDs:", found or "none - check battery, cable, board")
    elif c == "id":
        old, new = int(a[1]), int(a[2])
        ping(ser, old)
        pkt(ser, old, 13, bytes([new]))
        time.sleep(0.1)
        ping(ser, new)
        print("ID", old, "->", new, "ok")
    elif c == "move":
        move(ser, int(a[1]), a[2], a[3] if len(a) > 3 else 500)
        print("ok")
    elif c == "pos":
        sid = int(a[1])
        ping(ser, sid)
        d = read(ser, sid, 28)
        print("pos", d[0] | (d[1] << 8))
    elif c == "off":
        sid = int(a[1])
        ping(ser, sid)
        pkt(ser, sid, 31, b"\x00")
        print("unloaded")
    elif c == "sweep":
        sid = int(a[1])
        lo = int(a[2]) if len(a) > 2 else 350
        hi = int(a[3]) if len(a) > 3 else 650
        print("sweeping", lo, "<->", hi, " Ctrl-C to stop")
        while True:  # ping() inside move() catches a servo unplugged mid-sweep
            move(ser, sid, lo, 800)
            time.sleep(1.0)
            move(ser, sid, hi, 800)
            time.sleep(1.0)
    else:
        sys.exit(__doc__)


if __name__ == "__main__":
    try:
        main(sys.argv[1:])
    except ServoDisconnected as e:
        # motor disconnect: report and exit cleanly instead of hanging or crashing
        print("MOTOR DISCONNECT:", e, "- check the 3-pin cable and battery")
        sys.exit(2)
    except serial.SerialException as e:
        # USB cable / BusLinker gone mid-run
        print("BUS LOST:", e, "- BusLinker unplugged or unpowered")
        sys.exit(3)
    except KeyboardInterrupt:
        print("\nstopped")

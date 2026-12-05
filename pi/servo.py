#!/usr/bin/env python3
"""Hiwonder bus servo (HTD-35H) commands over the BusLinker.

Setup:  pip3 install pyserial
Usage:  python3 servo.py <command> [args]   (servo ID defaults to 1; add --id N)

  center                 move to 500 (mid-travel) over 1 s
  move POS [MS]          move to POS (0-1000) over MS milliseconds (default 1000)
  read                   print current position
  volt                   print supply voltage
  scan                   find which IDs (1-30) answer on the bus
  setid NEW              change the servo's ID (only ONE servo on the bus!)
  offset N               trim by N (-125..125, ~0.24 deg each), takes effect now
  saveoffset             store the current trim permanently
  getoffset              print stored trim
  unload / load          motor off (turn by hand) / motor on

Examples:
  python3 servo.py center
  python3 servo.py setid 3
  python3 servo.py --id 3 offset -12
  python3 servo.py --id 3 saveoffset
"""
import glob, sys, time
import serial

BAUD = 115200
BROADCAST = 254

def find_port():
    ports = glob.glob("/dev/cu.usbserial*") + glob.glob("/dev/cu.wchusbserial*") \
          + glob.glob("/dev/cu.usbmodem*") + glob.glob("/dev/ttyUSB*") + glob.glob("/dev/ttyACM*")
    if not ports:
        sys.exit("No BusLinker serial port found. Is the USB cable plugged in?")
    return ports[0]

def packet(sid, cmd, params=()):
    length = len(params) + 3
    body = [sid, length, cmd, *params]
    checksum = (~sum(body)) & 0xFF
    return bytes([0x55, 0x55, *body, checksum])

def send(ser, sid, cmd, params=()):
    ser.reset_input_buffer()
    ser.write(packet(sid, cmd, params))

def query(ser, sid, cmd, nbytes, timeout=0.1):
    """Send a read command and return the reply's parameter bytes (or None)."""
    send(ser, sid, cmd)
    deadline = time.time() + timeout
    buf = b""
    while time.time() < deadline:
        buf += ser.read(ser.in_waiting or 1)
        i = buf.find(b"\x55\x55")
        while i != -1 and len(buf) >= i + 6:
            ln = buf[i + 3]
            if len(buf) < i + 3 + ln:
                break
            frame = buf[i + 2 : i + 3 + ln]          # id, len, cmd, params..., checksum
            if frame[2] == cmd and frame[0] == sid and (~sum(frame[:-1])) & 0xFF == frame[-1]:
                return frame[3 : 3 + nbytes]
            i = buf.find(b"\x55\x55", i + 2)
    return None

def le16(v):
    v &= 0xFFFF
    return [v & 0xFF, v >> 8]

def s16(b):
    v = b[0] | (b[1] << 8)
    return v - 0x10000 if v & 0x8000 else v

def main():
    args = sys.argv[1:]
    sid = 1
    if "--id" in args:
        k = args.index("--id")
        sid = int(args[k + 1])
        del args[k : k + 2]
    if not args:
        sys.exit(__doc__)
    cmd, rest = args[0], args[1:]

    ser = serial.Serial(find_port(), BAUD, timeout=0.02)
    time.sleep(0.1)

    if cmd == "center":
        send(ser, sid, 1, le16(500) + le16(1000))
        print(f"ID {sid} -> 500")
    elif cmd == "move":
        pos = max(0, min(1000, int(rest[0])))
        ms = int(rest[1]) if len(rest) > 1 else 1000
        send(ser, sid, 1, le16(pos) + le16(ms))
        print(f"ID {sid} -> {pos} over {ms} ms")
    elif cmd == "read":
        r = query(ser, sid, 28, 2)
        print("no reply" if r is None else f"ID {sid} position: {s16(r)}")
    elif cmd == "volt":
        r = query(ser, sid, 27, 2)
        print("no reply" if r is None else f"ID {sid} supply: {(r[0] | r[1] << 8) / 1000:.2f} V")
    elif cmd == "scan":
        found = [i for i in range(1, 31) if query(ser, i, 14, 1, 0.05) is not None]
        print("IDs on bus:", found or "none (check battery power)")
    elif cmd == "setid":
        new = int(rest[0])
        send(ser, BROADCAST if sid == 1 and "--id" not in sys.argv else sid, 13, [new])
        time.sleep(0.1)
        r = query(ser, new, 14, 1)
        print(f"ID now {new}" if r is not None else "no reply at new ID; run scan")
    elif cmd == "offset":
        n = max(-125, min(125, int(rest[0])))
        send(ser, sid, 17, [n & 0xFF])
        print(f"ID {sid} trim {n} (not saved yet; run saveoffset)")
    elif cmd == "saveoffset":
        send(ser, sid, 18)
        print(f"ID {sid} trim saved")
    elif cmd == "getoffset":
        r = query(ser, sid, 19, 1)
        print("no reply" if r is None else f"ID {sid} stored trim: {r[0] - 256 if r[0] > 127 else r[0]}")
    elif cmd in ("unload", "load"):
        send(ser, sid, 31, [0 if cmd == "unload" else 1])
        print(f"ID {sid} motor {'off' if cmd == 'unload' else 'on'}")
    else:
        sys.exit(__doc__)
    ser.close()

if __name__ == "__main__":
    main()

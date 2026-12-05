#!/usr/bin/env python3
"""Dumbo web control.

    cd ~/dumbo && python3 dumbo_web.py

Then open the address it prints (http://<pi address>:8000) in a browser.
Buttons: walk/stop, faster/slower, gait, adjust each joint, save, motors off.
"""
import json, math, os, threading, time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import urlparse, parse_qs
import serial
from servo import find_port, send, query, le16, s16, BAUD

HERE = os.path.dirname(os.path.abspath(__file__))
CALF = os.path.join(HERE, "dumbo_calib.json")
GAITF = os.path.join(HERE, "dumbo_gaits.json")
CAL = json.load(open(CALF))
U = 1000 / 240.0
DT = 0.03
MOVE, TEMP_READ, VOLT_READ, LOAD = 1, 26, 27, 31

SIGN = {"FL": dict(hip=+1, knee=+1), "RL": dict(hip=+1, knee=-1),
        "FR": dict(hip=-1, knee=-1), "RR": dict(hip=-1, knee=+1)}
LEFT = ("FL", "RL")
GAITS = {"crawl": ({"FL": 0.0, "RR": 0.25, "FR": 0.5, "RL": 0.75}, 0.25),
         "trot":  ({"FL": 0.0, "RR": 0.0, "FR": 0.5, "RL": 0.5}, 0.5),
         "sync":  ({"FL": 0.0, "RR": 0.0, "FR": 0.0, "RL": 0.0}, 0.5)}
ORDER = ["crawl", "trot", "sync"]
# fixed walk shape (rear legs crouch 4 deg lower)
SHAPE = dict(stride=3.0, lift=8.0, bend=8.0, turn=0.0, front=0.0, rear=4.0, dir=1)
STEP = 10                              # joint adjust step, servo units (2.4 deg)
OFF_MAX = 150

JOINTS = {}
for _leg, _c in CAL.items():
    JOINTS[_c["hip_id"]] = (_leg, "hip")
    JOINTS[_c["crank_id"]] = (_leg, "knee")
IDS = sorted(JOINTS)


def clamp(v, lo, hi):
    return max(lo, min(hi, v))


def load_gaits():
    try:
        g = json.load(open(GAITF))
    except (OSError, ValueError):
        g = {}
    out = {}
    for n in ORDER:
        e = g.get(n, {})
        out[n] = {"period": float(e.get("params", {}).get("period", 4.0)),
                  "offsets": {int(k): int(v) for k, v in e.get("offsets", {}).items()}}
    return out


def save_gaits(g):
    json.dump({n: {"params": {"period": g[n]["period"]},
                   "offsets": {str(i): o for i, o in g[n]["offsets"].items() if o}} for n in ORDER},
              open(GAITF, "w"), indent=1)


class Robot:
    def __init__(self):
        self.ser = serial.Serial(find_port(), BAUD, timeout=0.02)
        time.sleep(0.1)

    def move(self, sid, pos, ms):
        send(self.ser, sid, MOVE, le16(int(round(clamp(pos, 0, 1000)))) + le16(int(ms)))

    def torque(self, on):
        for i in IDS:
            send(self.ser, i, LOAD, [1 if on else 0])

    def volt(self):
        r = query(self.ser, IDS[0], VOLT_READ, 2)
        return (r[0] | r[1] << 8) / 1000 if r and len(r) >= 2 else None

    def hottest(self):
        ts = [r[0] for r in (query(self.ser, i, TEMP_READ, 1) for i in IDS) if r]
        return max(ts) if ts else None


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



PORT = 8000


class Controller:
    def __init__(self, robot):
        self.r = robot
        self.lock = threading.Lock()
        self.gaits = load_gaits()
        self.gait = "crawl"
        self.period = self.gaits["crawl"]["period"]
        self.offsets = dict(self.gaits["crawl"]["offsets"])
        self.walking = False
        self.off = False
        self.gain, self.phase, self.cur_period = 0.0, 0.0, self.period
        self.volt, self.hot, self.last = robot.volt(), None, 0.0
        self.unsaved = False
        self.msg = "Standing. Press WALK."
        self.running = True
        for i, v in joint_targets(0.0, SHAPE, 0.0, 1, 1, self.gait, self.offsets).items():
            robot.move(i, v, 2500)
        time.sleep(2.6)

    def loop(self):
        while self.running:
            t0 = time.time()
            with self.lock:
                self.cur_period += clamp(self.period - self.cur_period, -4 * DT, 4 * DT)
                self.gain = clamp(self.gain + (DT / 0.6 if self.walking else -DT / 0.6), 0.0, 1.0)
                if not self.off:
                    if self.gain > 0:
                        self.phase = (self.phase + DT / self.cur_period) % 1.0
                    for i, v in joint_targets(self.phase, SHAPE, self.gain, 1, 1, self.gait, self.offsets).items():
                        self.r.move(i, v, DT * 1300)
                if time.time() - self.last > 3.0:
                    self.volt = self.r.volt() or self.volt
                    self.hot = self.r.hottest()
                    self.last = time.time()
            time.sleep(max(0.0, DT - (time.time() - t0)))

    def command(self, c, joint=None):
        with self.lock:
            if c == "walk":
                if self.off:
                    self._motors_on()
                self.walking = True; self.msg = "Walking."
            elif c == "stop":
                self.walking = False; self.msg = "Stopped."
            elif c == "faster":
                self.period = clamp(self.period - (0.25 if self.period <= 3 else 0.5), 0.8, 10.0); self.unsaved = True
            elif c == "slower":
                self.period = clamp(self.period + (0.25 if self.period < 3 else 0.5), 0.8, 10.0); self.unsaved = True
            elif c in ORDER:
                self.gait = c
                self.period = self.gaits[c]["period"]; self.offsets = dict(self.gaits[c]["offsets"])
                self.unsaved = False; self.msg = f"Gait {c}: saved settings loaded."
            elif c in ("plus", "minus", "zero") and joint in JOINTS:
                if c == "zero":
                    self.offsets[joint] = 0
                else:
                    self.offsets[joint] = clamp(self.offsets.get(joint, 0) + (STEP if c == "plus" else -STEP), -OFF_MAX, OFF_MAX)
                self.unsaved = True
                leg, j = JOINTS[joint]; self.msg = f"{leg} {j}: {self.offsets[joint] / U:+.1f} deg"
            elif c == "save":
                self.gaits[self.gait] = {"period": self.period, "offsets": dict(self.offsets)}
                save_gaits(self.gaits); self.unsaved = False; self.msg = f"Saved {self.gait}."
            elif c == "off":
                self.r.torque(False); self.off = True; self.walking = False; self.gain = 0.0
                self.msg = "Motors OFF. Press WALK or STAND to turn them back on."
            elif c == "stand":
                if self.off:
                    self._motors_on()
                self.walking = False; self.msg = "Standing."

    def _motors_on(self):
        self.r.torque(True); self.off = False
        for i, v in joint_targets(self.phase, SHAPE, 0.0, 1, 1, self.gait, self.offsets).items():
            self.r.move(i, v, 1500)
        time.sleep(1.5)

    def state(self):
        with self.lock:
            return {
                "status": "MOTORS OFF" if self.off else ("WALKING" if self.walking else "STANDING"),
                "gait": self.gait, "period": self.period, "unsaved": self.unsaved,
                "volt": self.volt, "hot": self.hot, "msg": self.msg,
                "joints": [{"id": i, "name": f"{JOINTS[i][0]} {JOINTS[i][1]}",
                            "deg": round(self.offsets.get(i, 0) / U, 1)} for i in IDS],
            }


PAGE = """<!doctype html><html><head><meta name=viewport content="width=device-width,initial-scale=1">
<title>Dumbo</title><style>
body{font-family:-apple-system,system-ui,sans-serif;margin:0;padding:16px;background:#f4f6f7;color:#1d2b30;max-width:560px}
h1{font-size:22px;margin:0 0 4px}#status{font-weight:700;font-size:18px}
.card{background:#fff;border-radius:12px;padding:14px;margin:12px 0;box-shadow:0 1px 3px #0002}
button{font-size:17px;padding:12px 14px;border:0;border-radius:10px;background:#e3e9eb;margin:3px;cursor:pointer}
button:active{transform:scale(.97)}.big{font-size:20px;padding:16px 22px}
.go{background:#2bb3a3;color:#fff}.stop{background:#55656b;color:#fff}.off{background:#d64545;color:#fff}
.sel{background:#2bb3a3;color:#fff}.save{background:#1d2b30;color:#fff}
table{width:100%;border-collapse:collapse}td{padding:4px 2px}td.v{width:80px;text-align:right;font-variant-numeric:tabular-nums}
.small{color:#55656b;font-size:14px}#msg{min-height:20px}
</style></head><body>
<h1>Dumbo</h1><div id=status></div><div class=small id=info></div>
<div class=card>
 <button class="big go" onclick="c('walk')">WALK</button>
 <button class="big stop" onclick="c('stop')">STOP</button>
 <button class="big off" onclick="c('off')">MOTORS OFF</button>
</div>
<div class=card><b>Speed</b> <span id=speed></span><br>
 <button onclick="c('slower')">Slower</button> <button onclick="c('faster')">Faster</button></div>
<div class=card><b>Gait</b><br><span id=gaits></span></div>
<div class=card><b>Joint adjustments</b> <span class=small>(for this gait)</span><table id=joints></table></div>
<div class=card><button class=save onclick="c('save')">SAVE this gait</button> <span id=unsaved class=small></span></div>
<div id=msg class=small></div>
<p class=small>Keyboard: space walk/stop, up/down speed, z motors off.</p>
<script>
let S={};
function c(cmd,j){fetch('/cmd?c='+cmd+(j?'&j='+j:''),{method:'POST'}).then(r=>r.json()).then(draw)}
function draw(s){S=s;
 status.textContent=s.status; status.style.color=s.status=='MOTORS OFF'?'#d64545':(s.status=='WALKING'?'#2bb3a3':'#1d2b30');
 let b=s.volt?s.volt.toFixed(1)+' V':'?'; info.textContent='battery '+b+(s.volt&&s.volt<10.6?'  LOW - charge':'')+'   hottest servo '+(s.hot??'?')+' C';
 speed.textContent=s.period.toFixed(2)+' s per step cycle';
 gaits.innerHTML=['crawl','trot','sync'].map(g=>`<button class="${g==s.gait?'sel':''}" onclick="c('${g}')">${g}</button>`).join('');
 joints.innerHTML=s.joints.map(j=>`<tr><td>${j.id}. ${j.name}</td><td class=v>${j.deg>0?'+':''}${j.deg.toFixed(1)}&deg;</td>
  <td><button onclick="c('minus',${j.id})">&minus;</button><button onclick="c('plus',${j.id})">+</button><button onclick="c('zero',${j.id})">0</button></td></tr>`).join('');
 unsaved.textContent=s.unsaved?'not saved':''; msg.textContent=s.msg;}
function poll(){fetch('/state').then(r=>r.json()).then(draw).catch(()=>{status.textContent='lost connection';})}
setInterval(poll,1000);poll();
document.addEventListener('keydown',e=>{
 if(e.key==' '){e.preventDefault();c(S.status=='WALKING'?'stop':'walk')}
 else if(e.key=='ArrowUp'){e.preventDefault();c('faster')}
 else if(e.key=='ArrowDown'){e.preventDefault();c('slower')}
 else if(e.key=='z'){c('off')}});
</script></body></html>"""

CTRL = None


class Handler(BaseHTTPRequestHandler):
    def log_message(self, *a):
        pass

    def _json(self, obj):
        data = json.dumps(obj).encode()
        self.send_response(200)
        self.send_header("Content-Type", "application/json")
        self.send_header("Content-Length", str(len(data)))
        self.end_headers()
        self.wfile.write(data)

    def do_GET(self):
        u = urlparse(self.path)
        if u.path == "/state":
            return self._json(CTRL.state())
        data = PAGE.encode()
        self.send_response(200)
        self.send_header("Content-Type", "text/html; charset=utf-8")
        self.send_header("Content-Length", str(len(data)))
        self.end_headers()
        self.wfile.write(data)

    def do_POST(self):
        u = urlparse(self.path)
        if u.path == "/cmd":
            q = parse_qs(u.query)
            j = q.get("j", [None])[0]
            CTRL.command(q.get("c", [""])[0], int(j) if j and j.isdigit() else None)
            return self._json(CTRL.state())
        self.send_response(404); self.end_headers()


def addresses():
    import socket, subprocess
    try:
        ips = subprocess.run(["hostname", "-I"], capture_output=True, text=True).stdout.split()
    except OSError:
        ips = []
    return [f"http://{ip}:{PORT}" for ip in ips if ":" not in ip] + [f"http://{socket.gethostname()}.local:{PORT}"]


def main():
    global CTRL
    robot = Robot()
    print("standing up...")
    CTRL = Controller(robot)
    threading.Thread(target=CTRL.loop, daemon=True).start()
    srv = ThreadingHTTPServer(("0.0.0.0", PORT), Handler)
    print("Dumbo web control is running. Open one of these in a browser:")
    for a in addresses():
        print("   ", a)
    print("Ctrl+C here to quit (robot stands and holds).")
    try:
        srv.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        CTRL.running = False
        time.sleep(0.1)
        robot.torque(True)
        for i, v in joint_targets(0.0, SHAPE, 0.0, 1, 1, CTRL.gait, CTRL.offsets).items():
            robot.move(i, v, 1200)
        time.sleep(0.3)
        robot.ser.close()
        print("quit: standing.")


if __name__ == "__main__":
    main()

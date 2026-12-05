# Runs the v9 body scripts in order and collects every log into dumbo_build/log_v9.txt (log.txt keeps the last one).
# Fusion Text Commands (Py):  exec(open('/Users/jolie/Downloads/dumbo_build/run_v9.py').read())
import time, traceback
B = '/Users/jolie/Downloads/dumbo_build/'
STEPS = ['v9_frame.py', 'v9_power.py', 'v9_casters.py', 'v9_mantle.py', 'v8_hardware.py', 's3_interf.py', 'export_body.py']
out = []
for s in STEPS:
    t0 = time.time()
    try:
        exec(open(B + s).read(), {})
        msg = open(B + 'log.txt').read()
    except Exception:
        msg = traceback.format_exc()
    out.append(f"===== {s} ({time.time()-t0:.0f}s) =====\n{msg}\n")
    open(B + 'log_v9.txt', 'w').write("\n".join(out))
    if 'Traceback' in msg: break
open(B + 'log_v9.txt', 'w').write("\n".join(out))
print("\n".join(out))

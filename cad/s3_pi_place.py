# re-place the (already imported) Pi STEP over its placeholder block and capture the position
exec(open('/Users/jolie/Downloads/dumbo_build/s3_lib.py').read())
import itertools
try:
    ph = comp_by_name("Raspberry Pi 4B"); keep = comp_by_name("Raspberry Pi 4B (STEP)")
    def dc(bb):
        mn, mx = bb.minPoint, bb.maxPoint
        return [mx.x-mn.x, mx.y-mn.y, mx.z-mn.z], [(mn.x+mx.x)/2, (mn.y+mx.y)/2, (mn.z+mx.z)/2]
    ph.isLightBulbOn = True; td, tc = dc(ph.boundingBox)
    keep.transform = adsk.core.Matrix3D.create()
    rd, rc = dc(keep.boundingBox)
    best = min(itertools.permutations(range(3)), key=lambda p: sum(abs(rd[i]-td[p[i]]) for i in range(3)))
    Rm = [[0,0,0],[0,0,0],[0,0,0]]
    for i in range(3): Rm[best[i]][i] = 1.0
    det = (Rm[0][0]*(Rm[1][1]*Rm[2][2]-Rm[1][2]*Rm[2][1]) - Rm[0][1]*(Rm[1][0]*Rm[2][2]-Rm[1][2]*Rm[2][0]) + Rm[0][2]*(Rm[1][0]*Rm[2][1]-Rm[1][1]*Rm[2][0]))
    if det < 0:
        for r in range(3): Rm[r][2] = -Rm[r][2]
    m = adsk.core.Matrix3D.create(); m.setWithArray([Rm[0][0],Rm[0][1],Rm[0][2],0, Rm[1][0],Rm[1][1],Rm[1][2],0, Rm[2][0],Rm[2][1],Rm[2][2],0, 0,0,0,1]); keep.transform = m
    nd, nc = dc(keep.boundingBox)
    T = keep.transform.copy(); tr = T.translation; tr.x += tc[0]-nc[0]; tr.y += tc[1]-nc[1]; tr.z += tc[2]-nc[2]; T.translation = tr; keep.transform = T
    ph.isLightBulbOn = False
    try: d.snapshots.add(); snap = "snap ok"
    except Exception as e: snap = f"snap {e}"
    try: keep.isGrounded = True
    except Exception: pass
    log("pi placed", R(keep.boundingBox.minPoint), R(keep.boundingBox.maxPoint), snap)
except Exception: log(traceback.format_exc())

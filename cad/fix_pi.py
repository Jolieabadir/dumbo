import traceback
try:
    import adsk.core, adsk.fusion, itertools
    app = adsk.core.Application.get(); d = adsk.fusion.Design.cast(app.activeProduct); root = d.rootComponent
    def dc(bb):
        mn, mx = bb.minPoint, bb.maxPoint
        return [mx.x-mn.x, mx.y-mn.y, mx.z-mn.z], [(mn.x+mx.x)/2, (mn.y+mx.y)/2, (mn.z+mx.z)/2]
    pis = [o for o in root.occurrences if o.component.name.startswith("Raspberry Pi 4B (STEP)")]
    ph = [o for o in root.occurrences if o.component.name.startswith("Raspberry Pi 4B") and "STEP" not in o.component.name][0]
    td, tc = dc(ph.boundingBox)
    keep = pis[0]
    for o in pis[1:]: o.deleteMe()
    keep.transform = adsk.core.Matrix3D.create(); keep.isLightBulbOn = True
    rd, rc = dc(keep.boundingBox)
    best = min(itertools.permutations(range(3)), key=lambda p: sum(abs(rd[i]-td[p[i]]) for i in range(3)))
    R = [[0,0,0],[0,0,0],[0,0,0]]
    for i in range(3): R[best[i]][i] = 1.0
    det = (R[0][0]*(R[1][1]*R[2][2]-R[1][2]*R[2][1]) - R[0][1]*(R[1][0]*R[2][2]-R[1][2]*R[2][0]) + R[0][2]*(R[1][0]*R[2][1]-R[1][1]*R[2][0]))
    if det < 0:
        for r in range(3): R[r][2] = -R[r][2]
    Rc = [sum(R[r][c]*rc[c] for c in range(3)) for r in range(3)]
    m = adsk.core.Matrix3D.create()
    m.setWithArray([R[0][0],R[0][1],R[0][2],tc[0]-Rc[0], R[1][0],R[1][1],R[1][2],tc[1]-Rc[1], R[2][0],R[2][1],R[2][2],tc[2]-Rc[2], 0,0,0,1])
    keep.transform = m; ph.isLightBulbOn = False
    nd, nc = dc(keep.boundingBox)
    # nudge if the placement landed off (measure and correct once)
    T = keep.transform.copy(); tr = T.translation; tr.x += tc[0]-nc[0]; tr.y += tc[1]-nc[1]; tr.z += tc[2]-nc[2]; T.translation = tr; keep.transform = T
    # mark the stray-Pi line in shots.py harmless: it now only re-shows the one correct Pi
    open('/Users/jolie/Downloads/dumbo_build/log.txt','w').write(f"pi placed at {[round(v*10) for v in dc(keep.boundingBox)[1]]} target {[round(v*10) for v in tc]}"); print("pi ok")
except Exception:
    open('/Users/jolie/Downloads/dumbo_build/log.txt','w').write(traceback.format_exc()); print(traceback.format_exc())

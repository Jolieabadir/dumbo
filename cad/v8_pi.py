exec(open('/Users/jolie/Downloads/dumbo_build/s3_lib.py').read())
import itertools
try:
    for o in list(root.occurrences):
        if "STEP" in o.component.name and "Pi" in o.component.name: o.deleteMe()
    ph = comp_by_name("Raspberry Pi 4B")
    before = root.occurrences.count
    im = app.importManager; opt = im.createSTEPImportOptions('/Users/jolie/Downloads/Raspberry Pi 4 Model B.STEP')
    im.importToTarget(opt, root)
    keep = root.occurrences.item(root.occurrences.count - 1); keep.component.name = "Raspberry Pi 4B (STEP)"
    def dc(bb):
        mn, mx = bb.minPoint, bb.maxPoint
        return [mx.x-mn.x, mx.y-mn.y, mx.z-mn.z], [(mn.x+mx.x)/2, (mn.y+mx.y)/2, (mn.z+mx.z)/2]
    td, tc = dc(ph.boundingBox)
    keep.transform = adsk.core.Matrix3D.create()
    rd, rc = dc(keep.boundingBox)
    best = min(itertools.permutations(range(3)), key=lambda p: sum(abs(rd[i]-td[p[i]]) for i in range(3)))
    Rm = [[0,0,0],[0,0,0],[0,0,0]]
    for i in range(3): Rm[best[i]][i] = 1.0
    det = (Rm[0][0]*(Rm[1][1]*Rm[2][2]-Rm[1][2]*Rm[2][1]) - Rm[0][1]*(Rm[1][0]*Rm[2][2]-Rm[1][2]*Rm[2][0]) + Rm[0][2]*(Rm[1][0]*Rm[2][1]-Rm[1][1]*Rm[2][0]))
    if det < 0:
        for r in range(3): Rm[r][2] = -Rm[r][2]
    m = adsk.core.Matrix3D.create()
    m.setWithArray([Rm[0][0],Rm[0][1],Rm[0][2],0, Rm[1][0],Rm[1][1],Rm[1][2],0, Rm[2][0],Rm[2][1],Rm[2][2],0, 0,0,0,1]); keep.transform = m
    nd, nc = dc(keep.boundingBox)
    T = keep.transform.copy(); tr = T.translation; tr.x += tc[0]-nc[0]; tr.y += tc[1]-nc[1]; tr.z += tc[2]-nc[2]; T.translation = tr; keep.transform = T
    # is the board upside down? the PCB (thin, large) should be at the bottom of the envelope
    holes = []
    for b in keep.bRepBodies:
        for f in b.faces:
            g = f.geometry
            if g.surfaceType == adsk.core.SurfaceTypes.CylinderSurfaceType and 1.25 < g.radius*10 < 1.5:
                c = R(f.pointOnFace); holes.append((round(c[0], 1), round(c[1], 1), round(c[2], 1)))
    ph.isLightBulbOn = False
    try: d.snapshots.add()
    except Exception: pass
    try: keep.isGrounded = True
    except Exception: pass
    xs = sorted(set((round(h[0]), round(h[1])) for h in holes))
    P = json.load(open(B + 'params.json')); 
    # cluster into 4 hole centres
    cl = []
    for x, y in xs:
        for c in cl:
            if abs(c[0]-x) < 4 and abs(c[1]-y) < 4: break
        else: cl.append((x, y))
    if len(cl) == 4: P['PI_HOLES'] = [list(c) for c in cl]; json.dump(P, open(B + 'params.json', 'w'), indent=1)
    zs = sorted(set(h[2] for h in holes))
    log("pi bb", R(keep.boundingBox.minPoint), R(keep.boundingBox.maxPoint), "holes", cl, "z", zs[:6])
except Exception: log(traceback.format_exc())

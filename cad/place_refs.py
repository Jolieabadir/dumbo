import traceback
try:
    import adsk.core, adsk.fusion, math, itertools
    app = adsk.core.Application.get(); d = adsk.fusion.Design.cast(app.activeProduct); root = d.rootComponent
    log = []
    def occ(pref):
        for o in root.allOccurrences:
            if o.component.name.startswith(pref): return o
    def dims_center(bb):
        mn, mx = bb.minPoint, bb.maxPoint
        return [mx.x-mn.x, mx.y-mn.y, mx.z-mn.z], [(mn.x+mx.x)/2, (mn.y+mx.y)/2, (mn.z+mx.z)/2]
    def all_bodies(o):
        out = list(o.bRepBodies)
        for c in root.allOccurrences:
            if c.fullPathName.startswith(o.fullPathName + "+"):
                out += list(c.bRepBodies)
        return out
    def occ_bbox(o):
        return o.boundingBox
    def matrix(R, t):   # R: 3x3 list rows, t: translation
        m = adsk.core.Matrix3D.create()
        m.setWithArray([R[0][0],R[0][1],R[0][2],t[0], R[1][0],R[1][1],R[1][2],t[1], R[2][0],R[2][1],R[2][2],t[2], 0,0,0,1])
        return m
    def perm_rotation(ref_dims, tgt_dims):
        best = None
        for p in itertools.permutations(range(3)):
            err = sum(abs(ref_dims[i]-tgt_dims[p[i]]) for i in range(3))
            if best is None or err < best[0]: best = (err, p)
        p = best[1]
        R = [[0,0,0],[0,0,0],[0,0,0]]
        for i in range(3): R[p[i]][i] = 1.0          # ref axis i -> world axis p[i]
        det = (R[0][0]*(R[1][1]*R[2][2]-R[1][2]*R[2][1]) - R[0][1]*(R[1][0]*R[2][2]-R[1][2]*R[2][0]) + R[0][2]*(R[1][0]*R[2][1]-R[1][1]*R[2][0]))
        if det < 0:
            for r in range(3): R[r][2] = -R[r][2]
        return R
    def apply(R, v): return [sum(R[r][c]*v[c] for c in range(3)) for r in range(3)]
    # ---- battery and Pi: move REF onto placeholder ----
    for ref_pref, ph_pref in (("REF TalentCell", "Battery 12V"), ("REF Raspberry", "Raspberry Pi")):
        ref = occ(ref_pref); ph = occ(ph_pref)
        rd, rc = dims_center(occ_bbox(ref)); td, tc = dims_center(occ_bbox(ph))
        R = perm_rotation(rd, td)
        Rc = apply(R, rc); t = [tc[i]-Rc[i] for i in range(3)]
        ref.transform = matrix(R, t)
        ph.isLightBulbOn = False
        log.append(f"{ph_pref}: ref dims {[round(x*10,1) for x in rd]} -> target {[round(x*10,1) for x in td]}")
    # ---- servos: copy REF servo into the 8 placeholder positions ----
    ref = occ("REF Lewansoul"); chassis = occ("Chassis")
    rd, rc = dims_center(occ_bbox(ref))
    axes = sorted(range(3), key=lambda i: rd[i])            # small -> large
    ax_w, ax_s, ax_l = axes[0], axes[1], axes[2]              # 24.7 width, 36.5 shaft(with gear), 45.2 long
    # which end of the shaft axis has the gear? look for small cylindrical faces
    cs = []
    for b in all_bodies(ref):
        for f in b.faces:
            g = f.geometry
            if g.surfaceType == adsk.core.SurfaceTypes.CylinderSurfaceType and g.radius < 0.45:
                c = f.centroid; cs.append([c.x, c.y, c.z][ax_s])
    shaft_sign = 1.0 if (sum(cs)/len(cs) > rc[ax_s] if cs else True) else -1.0
    log.append(f"servo ref dims {[round(x*10,1) for x in rd]} width/shaft/long axes {ax_w},{ax_s},{ax_l} gear toward {'+' if shaft_sign>0 else '-'}")
    placed = 0
    for b in list(chassis.component.bRepBodies):
        if not b.name.startswith("Servo ") or b.name.endswith("shaft"): continue
        td, tc = dims_center(b.boundingBox)     # X = 24.7, Y = 45.2 (long, vertical), Z = 29 (shaft axis)
        fy_world = 1.0 if tc[2] > 0 else -1.0    # pods at world Z sign; shaft must point OUTWARD (away from centre)
        # rotation: ref width axis -> world X, ref long axis -> world Y, ref shaft axis * shaft_sign -> world Z * fy_world
        R = [[0,0,0],[0,0,0],[0,0,0]]
        R[0][ax_w] = 1.0; R[1][ax_l] = 1.0; R[2][ax_s] = shaft_sign * fy_world
        det = (R[0][0]*(R[1][1]*R[2][2]-R[1][2]*R[2][1]) - R[0][1]*(R[1][0]*R[2][2]-R[1][2]*R[2][0]) + R[0][2]*(R[1][0]*R[2][1]-R[1][1]*R[2][0]))
        if det < 0: R[0][ax_w] = -1.0
        # target: body (29 deep) centred on placeholder; ref bbox includes gear (36.5) so shift back by half the gear height
        gear = rd[ax_s] - td[2]
        tcen = [tc[0], tc[1], tc[2] + fy_world * gear/2]
        Rc = apply(R, rc); t = [tcen[i]-Rc[i] for i in range(3)]
        chassis.component.occurrences.addExistingComponent(ref.component, matrix(R, t)).component
        b.isLightBulbOn = False
        for s in chassis.component.bRepBodies:
            if s.name == b.name + " shaft": s.isLightBulbOn = False
        placed += 1
    ref.deleteMe()
    log.append(f"{placed} servos placed")
    open('/Users/jolie/Downloads/dumbo_build/log.txt','w').write("\n".join(log)); print("\n".join(log))
except Exception:
    open('/Users/jolie/Downloads/dumbo_build/log.txt','w').write(traceback.format_exc()); print(traceback.format_exc())

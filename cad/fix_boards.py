import traceback
try:
    import adsk.core, adsk.fusion
    app = adsk.core.Application.get(); d = adsk.fusion.Design.cast(app.activeProduct); root = d.rootComponent
    mm = app.measureManager; out = []
    def occ(name): return [o for o in root.occurrences if o.component.name == name][0]
    def all_leaf_occs(occs):
        for o in occs:
            yield o
            yield from all_leaf_occs(o.childOccurrences)
    def near(bb, pad):
        res = []
        for o in all_leaf_occs(root.occurrences):
            if not o.isLightBulbOn or not o.isVisible: continue
            ob = o.boundingBox
            if ob.maxPoint.x < bb.minPoint.x-pad or ob.minPoint.x > bb.maxPoint.x+pad: continue
            if ob.maxPoint.y < bb.minPoint.y-pad or ob.minPoint.y > bb.maxPoint.y+pad: continue
            if ob.maxPoint.z < bb.minPoint.z-pad or ob.minPoint.z > bb.maxPoint.z+pad: continue
            res.append(o)
        return res
    def gap(target):
        best, who = 1e9, ""
        tb = target.boundingBox
        for o in near(tb, 1.0):
            if o == target or o.component == target.component or o.component.name in ("Chassis",): continue
            for b in o.bRepBodies:
                if not b.isLightBulbOn: continue
                for tbdy in target.bRepBodies:
                    try:
                        v = mm.measureMinimumDistance(tbdy, b).value*10
                        if v < best: best, who = v, o.component.name + "/" + b.name
                    except Exception: pass
        return best, who
    def move(o, dx, dz):   # mm, Fusion X (fore-aft) and Z (lateral)
        tf = o.transform; m = adsk.core.Matrix3D.create(); m.translation = adsk.core.Vector3D.create(dx/10, 0, dz/10)
        tf.transformBy(m); o.transform = tf; adsk.doEvents()
    # BusLinker: sits at lateral 44..76 (left, Fusion -Z), x -22.5..22.5. Try fore/aft shifts first, then small lateral nudges.
    bus = occ("BusLinker"); buck = occ("DC-DC converter")
    out.append("before: bus gap %.1f (%s) | buck gap %.1f (%s)" % (gap(bus) + gap(buck)))
    # buck (right, +Z, lateral 54..76): slide 6 mm inward toward the battery (battery edge at 42.5)
    move(buck, 0, -6.0); g = gap(buck); out.append("buck -6 lateral: %.1f (%s)" % g)
    # BusLinker candidates: (dx, dz) cumulative from original
    cands = [(0, 1.5), (-50, 0), (50, 0), (-48, 4), (48, 4)]
    cur = (0.0, 0.0); chosen = None
    for dx, dz in cands:
        move(bus, dx-cur[0], dz-cur[1]); cur = (dx, dz)
        g = gap(bus); out.append(f"bus dx {dx} dz {dz}: {g[0]:.1f} ({g[1]})")
        if g[0] >= 3.0: chosen = (dx, dz); break
    if chosen is None:
        move(bus, -cur[0], -cur[1]); out.append("no clean BusLinker spot; restored")
    else:
        out.append(f"BusLinker moved by {chosen}")
    if d.snapshots.hasPendingSnapshot: d.snapshots.add()
    open('/Users/jolie/Downloads/dumbo_build/log.txt','w').write("\n".join(out)); print("\n".join(out))
except Exception:
    open('/Users/jolie/Downloads/dumbo_build/log.txt','w').write(traceback.format_exc())

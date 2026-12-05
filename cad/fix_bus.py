import traceback
try:
    import adsk.core, adsk.fusion
    app = adsk.core.Application.get(); d = adsk.fusion.Design.cast(app.activeProduct); root = d.rootComponent
    mm = app.measureManager; out = []
    bus = [o for o in root.occurrences if o.component.name == "BusLinker"][0]
    b = bus.boundingBox
    cx = (b.minPoint.x+b.maxPoint.x)/2; cz = (b.minPoint.z+b.maxPoint.z)/2
    # stack the BusLinker on 4 mm standoffs above the Pi 4B (Pi top at 179 mm) -> bottom at 183 mm, centred
    dy = 18.3 - b.minPoint.y
    tf = bus.transform; m = adsk.core.Matrix3D.create(); m.translation = adsk.core.Vector3D.create(-cx, dy, -cz)
    tf.transformBy(m); bus.transform = tf; adsk.doEvents()
    if d.snapshots.hasPendingSnapshot: d.snapshots.add()
    def walk(occs):
        for o in occs:
            yield o; yield from walk(o.childOccurrences)
    best, who = 1e9, ""
    for o in walk(root.occurrences):
        if o == bus or not o.isLightBulbOn: continue
        for bb in o.bRepBodies:
            if not bb.isLightBulbOn: continue
            for tb in bus.bRepBodies:
                try:
                    v = mm.measureMinimumDistance(tb, bb).value*10
                    if v < best: best, who = v, o.component.name + "/" + bb.name
                except Exception: pass
    nb = bus.boundingBox
    out.append(f"BusLinker now x {nb.minPoint.x*10:.1f}..{nb.maxPoint.x*10:.1f} h {nb.minPoint.y*10:.1f}..{nb.maxPoint.y*10:.1f} z {nb.minPoint.z*10:.1f}..{nb.maxPoint.z*10:.1f}; nearest {who} {best:.1f} mm")
    open('/Users/jolie/Downloads/dumbo_build/log.txt','w').write("\n".join(out)); print("\n".join(out))
except Exception:
    open('/Users/jolie/Downloads/dumbo_build/log.txt','w').write(traceback.format_exc())

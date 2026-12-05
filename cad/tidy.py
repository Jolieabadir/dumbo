import traceback
try:
    import adsk.core, adsk.fusion
    app = adsk.core.Application.get(); d = adsk.fusion.Design.cast(app.activeProduct); root = d.rootComponent
    tmp = adsk.fusion.TemporaryBRepManager.get()
    def P(v): return adsk.core.Point3D.create(*v)
    def dc(bb):
        mn, mx = bb.minPoint, bb.maxPoint
        return [(mn.x+mx.x)/2, (mn.y+mx.y)/2, (mn.z+mx.z)/2]
    n_hidden = 0; log = []
    for o in root.occurrences:
        comp = o.component; name = comp.name
        if name == "Chassis":
            for b in comp.bRepBodies:
                if b.name.startswith("Servo"): b.isLightBulbOn = False; n_hidden += 1     # old placeholder boxes + shaft stubs
        if name.startswith("Thigh "):
            for b in comp.bRepBodies:
                if b.name in ("fork bridge v3",) or b.name.startswith(("pin hip","pin knee")): b.isLightBulbOn = False; n_hidden += 1
            # replace the boxy bridge with a rounded bar between the two hip hubs
            H = dc([b for b in comp.bRepBodies if b.name=="pin hip"][0].boundingBox)
            out = 1.0 if H[2] > 0 else -1.0
            bf = comp.features.baseFeatures.add(); bf.startEdit()
            try:
                a = [H[0], H[1], H[2]]; b2 = [H[0], H[1], H[2]-out*4.4]
                bb = comp.bRepBodies.add(tmp.createCylinderOrCone(P(a), 0.75, P(b2), 0.75), bf); bb.name = "hip bridge v4"
            finally: bf.finishEdit()
        if name.startswith("Shank "):
            for b in comp.bRepBodies:
                if b.name.startswith("pin pushrod"): b.isLightBulbOn = False; n_hidden += 1
        if name.startswith("Crank "):
            for b in comp.bRepBodies:
                if b.name.startswith("pin "): b.isLightBulbOn = False; n_hidden += 1
    exec(open('/Users/jolie/Downloads/dumbo_build/looks.py').read())
    log.append(f"hidden {n_hidden} stubs/pins; hip bridges rounded")
    open('/Users/jolie/Downloads/dumbo_build/log.txt','w').write("\n".join(log)); print("\n".join(log))
except Exception:
    open('/Users/jolie/Downloads/dumbo_build/log.txt','w').write(traceback.format_exc()); print(traceback.format_exc())

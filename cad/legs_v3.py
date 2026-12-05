import traceback
try:
    import adsk.core, adsk.fusion, math
    app = adsk.core.Application.get(); d = adsk.fusion.Design.cast(app.activeProduct); root = d.rootComponent
    tmp = adsk.fusion.TemporaryBRepManager.get()
    def P(v): return adsk.core.Point3D.create(*v)
    def dc(bb):
        mn, mx = bb.minPoint, bb.maxPoint
        return [(mn.x+mx.x)/2, (mn.y+mx.y)/2, (mn.z+mx.z)/2]
    def add(comp, bf, body, name):
        b = comp.bRepBodies.add(body, bf); b.name = name; return b
    def cone(p1, r1, p2, r2): return tmp.createCylinderOrCone(P(p1), r1, P(p2), r2)
    def box(c, dims):
        obb = adsk.core.OrientedBoundingBox3D.create(P(c), adsk.core.Vector3D.create(1,0,0), adsk.core.Vector3D.create(0,1,0), *dims)
        return tmp.createBox(obb)
    def hide(comp, prefixes):
        for b in comp.bRepBodies:
            if b.name.startswith(prefixes): b.isLightBulbOn = False
    log = []
    for o in root.occurrences:
        n = o.component.name; comp = o.component
        if n.startswith("Thigh "):
            H = dc([b for b in comp.bRepBodies if b.name=="pin hip"][0].boundingBox)
            K = dc([b for b in comp.bRepBodies if b.name=="pin knee"][0].boundingBox)
            hide(comp, ("thigh link","fork rail","fork boss","fork bridge","knee axle"))
            out = 1.0 if H[2] > 0 else -1.0
            bf = comp.features.baseFeatures.add(); bf.startEdit()
            try:
                for k, dz in enumerate((0.0, -out*4.4)):
                    a = [H[0],H[1],H[2]+dz]; b = [K[0],K[1],K[2]+dz]
                    add(comp, bf, cone(a, 0.9, b, 0.7), f"fork rail v3 {k}")          # 18 -> 14 mm taper
                    add(comp, bf, tmp.createSphere(P(a), 1.05), f"hip boss v3 {k}")   # 21 mm hub at hip
                    add(comp, bf, tmp.createSphere(P(b), 0.7), f"knee boss v3 {k}")   # 14 mm hub at knee
                mid = [H[0]*0.7+K[0]*0.3, H[1]*0.7+K[1]*0.3, H[2]-out*2.2]
                add(comp, bf, box(mid, [1.8, 1.8, 4.4]), "fork bridge v3")
                add(comp, bf, cone([K[0],K[1],K[2]-out*4.4], 0.4, [K[0],K[1],K[2]], 0.4), "knee axle v3")
            finally: bf.finishEdit()
            log.append(f"{n} ok")
        elif n.startswith("Shank "):
            K = dc([b for b in comp.bRepBodies if b.name=="shank link"][0].boundingBox)   # centre of the old link, not the knee
            link = [b for b in comp.bRepBodies if b.name=="shank link"][0]
            mn, mx = link.boundingBox.minPoint, link.boundingBox.maxPoint
            top = [ (mn.x+mx.x)/2, mx.y, (mn.z+mx.z)/2 ]; bot = [ (mn.x+mx.x)/2, mn.y, (mn.z+mx.z)/2 ]
            # recover the actual axis from the ankle sphere and pushrod pin
            F = dc([b for b in comp.bRepBodies if b.name=="ankle"][0].boundingBox)
            Pp = dc([b for b in comp.bRepBodies if b.name=="pin pushrod"][0].boundingBox)
            # knee point = extend from ankle through pushrod pin by the known ratio (pushrod is 25 mm below knee, shank 70)
            v = [F[i]-Pp[i] for i in range(3)]; L = math.sqrt(sum(x*x for x in v)); u = [x/L for x in v]
            Kp = [Pp[i] - u[i]*2.5 for i in range(3)]
            hide(comp, ("shank link",))
            bf = comp.features.baseFeatures.add(); bf.startEdit()
            try:
                add(comp, bf, cone(Kp, 0.8, F, 0.55), "shank v3")                  # 16 -> 11 mm taper
                add(comp, bf, tmp.createSphere(P(Pp), 0.7), "pushrod boss v3")     # 14 mm hub
                add(comp, bf, tmp.createSphere(P(F), 0.8), "ankle v3")
            finally: bf.finishEdit()
            log.append(f"{n} ok")
        elif n.startswith("Pushrod "):
            pr = [b for b in comp.bRepBodies if b.name=="pushrod"][0]
            mn, mx = pr.boundingBox.minPoint, pr.boundingBox.maxPoint
            log.append(f"{n} kept 8 mm")
    open('/Users/jolie/Downloads/dumbo_build/log.txt','w').write("\n".join(log)); print("\n".join(log))
except Exception:
    open('/Users/jolie/Downloads/dumbo_build/log.txt','w').write(traceback.format_exc()); print(traceback.format_exc())

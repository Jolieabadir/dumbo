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
    def cyl(p1, p2, r): return tmp.createCylinderOrCone(P(p1), r, P(p2), r)
    def box(c, dims):
        obb = adsk.core.OrientedBoundingBox3D.create(P(c), adsk.core.Vector3D.create(1,0,0), adsk.core.Vector3D.create(0,1,0), *dims)
        return tmp.createBox(obb)
    log = []
    for o in root.occurrences:
        n = o.component.name; comp = o.component
        if n.startswith("Thigh "):
            H = dc([b for b in comp.bRepBodies if b.name=="pin hip"][0].boundingBox)
            K = dc([b for b in comp.bRepBodies if b.name=="pin knee"][0].boundingBox)
            for b in list(comp.bRepBodies):
                if b.name == "thigh link": b.isLightBulbOn = False
            out = 1.0 if H[2] > 0 else -1.0                # leg plane is on the +/-Z (world) side of the pod
            bf = comp.features.baseFeatures.add(); bf.startEdit()
            try:
                # fork: two 6 mm-radius rails, 44 mm apart (straddling the 36 mm servo + adapters), joined by a 12 mm bridge below the hip
                for k, dz in enumerate((0.0, -out*4.4)):
                    add(comp, bf, cyl([H[0],H[1],H[2]+dz], [K[0],K[1],K[2]+dz], 0.6), f"fork rail {k}")
                    add(comp, bf, tmp.createSphere(P([H[0],H[1],H[2]+dz]), 0.9), f"fork boss {k}")
                mid = [(H[0]+K[0])/2*0.35 + H[0]*0.65, (H[1]+K[1])/2*0.35 + H[1]*0.65, H[2]-out*2.2]
                add(comp, bf, box(mid, [1.4, 1.4, 4.4]), "fork bridge")
                add(comp, bf, cyl([K[0],K[1],K[2]-out*4.4], [K[0],K[1],K[2]], 0.7), "knee axle")
            finally: bf.finishEdit()
            log.append(f"{n}: fork")
        elif n.startswith("Shank "):
            foot = [b for b in comp.bRepBodies if b.name=="foot"][0]; F = dc(foot.boundingBox)
            link = [b for b in comp.bRepBodies if b.name=="shank link"][0]
            foot.isLightBulbOn = False
            bf = comp.features.baseFeatures.add(); bf.startEdit()
            try:
                # TPU pad: 22 mm dia x 8 mm disc under the ball, ball kept as ankle
                add(comp, bf, tmp.createSphere(P(F), 0.8), "ankle")
                add(comp, bf, cyl([F[0],F[1]-0.8,F[2]], [F[0],F[1]-0.8+0.8,F[2]], 1.1), "foot pad")
            finally: bf.finishEdit()
            log.append(f"{n}: pad foot")
    open('/Users/jolie/Downloads/dumbo_build/log.txt','w').write("\n".join(log)); print("\n".join(log))
except Exception:
    open('/Users/jolie/Downloads/dumbo_build/log.txt','w').write(traceback.format_exc()); print(traceback.format_exc())

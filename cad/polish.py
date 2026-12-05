import traceback
try:
    import adsk.core, adsk.fusion, re
    app = adsk.core.Application.get(); d = adsk.fusion.Design.cast(app.activeProduct); root = d.rootComponent
    tmp = adsk.fusion.TemporaryBRepManager.get(); GS = 78.4
    def W(x, y, z): return adsk.core.Point3D.create(x/10, (z+GS)/10, -y/10)
    log = []
    # 1. drop shell + ears 24 mm
    for o in root.occurrences:
        if o.component.name.startswith(("Mantle", "Ear")):
            T = o.transform.copy(); tr = T.translation; tr.y -= 2.4; T.translation = tr; o.transform = T
    log.append("shell lowered")
    # 2. caster slide blocks -> rounded bosses
    for o in root.occurrences:
        if o.component.name.startswith("Caster slide"):
            bc = o.component; tag = re.search(r"Caster slide (\w\w)", bc.name).group(1)
            fx = 1 if tag[0]=="F" else -1; fy = 1 if tag[1]=="L" else -1
            for b in bc.bRepBodies: b.isLightBulbOn = False
            bf = bc.features.baseFeatures.add(); bf.startEdit()
            try:
                b = bc.bRepBodies.add(tmp.createCylinderOrCone(W(fx*128, fy*84, 62), 0.9, W(fx*128, fy*84, 18), 0.9), bf); b.name = "slide boss"
                b2 = bc.bRepBodies.add(tmp.createSphere(W(fx*128, fy*84, 62), 0.9), bf); b2.name = "boss cap"
            finally: bf.finishEdit()
    log.append("slide bosses")
    # 3. thinner foot pads
    for o in root.occurrences:
        if o.component.name.startswith("Shank"):
            sc = o.component
            pad = [b for b in sc.bRepBodies if b.name=="foot pad"][0]
            mn, mx = pad.boundingBox.minPoint, pad.boundingBox.maxPoint
            cx, cz, top = (mn.x+mx.x)/2, (mn.z+mx.z)/2, mx.y
            pad.isLightBulbOn = False
            bf = sc.features.baseFeatures.add(); bf.startEdit()
            try:
                b = sc.bRepBodies.add(tmp.createCylinderOrCone(adsk.core.Point3D.create(cx, top, cz), 1.25, adsk.core.Point3D.create(cx, top-0.5, cz), 1.25), bf); b.name = "foot pad v2"
            finally: bf.finishEdit()
    log.append("pads 5 mm")
    exec(open('/Users/jolie/Downloads/dumbo_build/looks.py').read())
    # 4. reset all joints
    for j in root.asBuiltJoints:
        try:
            if j.jointMotion.jointType == adsk.fusion.JointTypes.RevoluteJointType: j.jointMotion.rotationValue = 0
            elif j.jointMotion.jointType == adsk.fusion.JointTypes.SliderJointType: j.jointMotion.slideValue = 0
        except Exception: pass
    open('/Users/jolie/Downloads/dumbo_build/log.txt','w').write("\n".join(log)); print("\n".join(log))
except Exception:
    open('/Users/jolie/Downloads/dumbo_build/log.txt','w').write(traceback.format_exc()); print(traceback.format_exc())

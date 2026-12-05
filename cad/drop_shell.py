import traceback
try:
    import adsk.core, adsk.fusion
    app = adsk.core.Application.get(); d = adsk.fusion.Design.cast(app.activeProduct); root = d.rootComponent
    log = []
    for o in root.occurrences:
        if o.component.name.startswith(("Mantle","Ear")):
            log.append(f"{o.component.name} grounded={o.isGrounded}")
            o.isGrounded = False
            comp = o.component
            bodies = adsk.core.ObjectCollection.create()
            for b in comp.bRepBodies: bodies.add(b)
            T = adsk.core.Matrix3D.create(); T.translation = adsk.core.Vector3D.create(0, -7.2, 0)
            mi = comp.features.moveFeatures.createInput2(bodies); mi.defineAsFreeMove(T)
            comp.features.moveFeatures.add(mi)
    log.append(str([(o.component.name, round(o.boundingBox.minPoint.y*10)) for o in root.occurrences if o.component.name.startswith(("Mantle","Ear"))]))
    open('/Users/jolie/Downloads/dumbo_build/log.txt','w').write("\n".join(log)); print("\n".join(log))
except Exception:
    open('/Users/jolie/Downloads/dumbo_build/log.txt','w').write(traceback.format_exc()); print(traceback.format_exc())

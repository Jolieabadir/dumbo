exec(open('/Users/jolie/Downloads/dumbo_build/s3_lib.py').read())
try:
    o = comp_by_name("HTD-35H (STEP master)")
    if not o:
        im = app.importManager; opt = im.createSTEPImportOptions('/Users/jolie/Downloads/htd35h/servo.step'); im.importToTarget(opt, root)
        o = root.occurrences.item(root.occurrences.count - 1); o.component.name = "HTD-35H (STEP master)"
    o.transform = adsk.core.Matrix3D.create()
    allo = [o]; i = 0
    while i < len(allo): allo += list(allo[i].childOccurrences); i += 1
    bb = o.boundingBox; mn = bb.minPoint; mx = bb.maxPoint
    circ = []
    for oc in allo:
        for b in oc.bRepBodies:
            for f in b.faces:
                g = f.geometry
                if g.surfaceType == adsk.core.SurfaceTypes.CylinderSurfaceType and g.radius*10 > 4:
                    a = g.axis; p = g.origin
                    circ.append((round(g.radius*10, 2), [round(p.x*10,1), round(p.y*10,1), round(p.z*10,1)], [round(a.x,2), round(a.y,2), round(a.z,2)], b.name, oc.name))
    circ.sort(key=lambda c: -c[0])
    log("fusion-frame bbox mm", [round(mn.x*10,1), round(mn.y*10,1), round(mn.z*10,1)], [round(mx.x*10,1), round(mx.y*10,1), round(mx.z*10,1)], "bodies", sum(oc.bRepBodies.count for oc in allo), *circ[:14])
except Exception: log(traceback.format_exc())

import traceback
try:
    import adsk.core, adsk.fusion
    app = adsk.core.Application.get(); d = adsk.fusion.Design.cast(app.activeProduct); root = d.rootComponent
    out = []
    def bb(b): return f"x {b.minPoint.x*10:.1f}..{b.maxPoint.x*10:.1f} h {b.minPoint.y*10:.1f}..{b.maxPoint.y*10:.1f} z {b.minPoint.z*10:.1f}..{b.maxPoint.z*10:.1f}"
    for o in root.occurrences:
        n = o.component.name
        if n.startswith(("BusLinker","DC-DC","Battery","Caster housing","Chassis","Raspberry")) or "LX-16A" in n or "Lewansoul" in n:
            out.append(f"OCC {n} vis={o.isLightBulbOn} {bb(o.boundingBox)} parent-feature-count={o.component.features.count}")
            for b in o.bRepBodies:
                out.append(f"   body {b.name} vis={b.isLightBulbOn} {bb(b.boundingBox)}")
    ch = [o for o in root.occurrences if o.component.name=="Chassis"][0]
    for b in ch.component.bRepBodies: out.append(f"chassis body {b.name}")
    for j in root.asBuiltJoints:
        if any(k in j.name for k in ("Bus","DC","Battery","Pi")): out.append("joint " + j.name)
    open('/Users/jolie/Downloads/dumbo_build/log.txt','w').write("\n".join(out)); print("done")
except Exception:
    open('/Users/jolie/Downloads/dumbo_build/log.txt','w').write(traceback.format_exc())

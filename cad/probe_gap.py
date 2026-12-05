import traceback
try:
    import adsk.core, adsk.fusion, math
    app = adsk.core.Application.get(); d = adsk.fusion.Design.cast(app.activeProduct); root = d.rootComponent
    mm = app.measureManager; out = []
    def bb(o):
        b = o.boundingBox; return f"x {b.minPoint.x*10:.0f}..{b.maxPoint.x*10:.0f} y {b.minPoint.y*10:.0f}..{b.maxPoint.y*10:.0f} z {b.minPoint.z*10:.0f}..{b.maxPoint.z*10:.0f}"
    for o in root.occurrences:
        n = o.component.name
        if n.startswith(("Caster", "Thigh FL", "Shank FL", "Crank FL", "Pushrod FL")):
            out.append(f"{n} [{o.isLightBulbOn}] {bb(o)} bodies=" + ",".join(f"{b.name}({b.isLightBulbOn})" for b in o.bRepBodies))
    legs = [o for o in root.occurrences if o.component.name.startswith(("Thigh FL","Shank FL","Crank FL","Pushrod FL"))]
    cas = [o for o in root.occurrences if o.component.name.startswith(("Caster arm FL","Caster housing FL","Caster arm RL","Caster housing RL"))]
    for a in legs:
        for ba in a.bRepBodies:
            for c in cas:
                for bc in c.bRepBodies:
                    try:
                        r = mm.measureMinimumDistance(ba, bc)
                        out.append(f"{a.component.name}/{ba.name} <-> {c.component.name}/{bc.name}: {r.value*10:.1f} mm")
                    except Exception as e: out.append(f"ERR {ba.name} {bc.name} {e}")
    open('/Users/jolie/Downloads/dumbo_build/log.txt','w').write("\n".join(out)); print("done")
except Exception:
    open('/Users/jolie/Downloads/dumbo_build/log.txt','w').write(traceback.format_exc())

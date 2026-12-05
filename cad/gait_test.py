import traceback
try:
    import adsk.core, adsk.fusion, math
    app = adsk.core.Application.get(); d = adsk.fusion.Design.cast(app.activeProduct); root = d.rootComponent
    def J(name): return [x for x in root.asBuiltJoints if x.name == name][0]
    # make sure the loop is closed and all joints are enabled
    for t in ("FL","FR","RL","RR"):
        for n in ("Pushrod", "Crank tip", "Crank", "Knee", "Hip"):
            J(f"{n} {t}").isSuppressed = False
        for o in root.occurrences:
            if o.component.name.startswith(f"Pushrod {t}"): o.isLightBulbOn = True
        J(f"Hip {t}").jointMotion.rotationValue = 0; J(f"Crank {t}").jointMotion.rotationValue = 0
    adsk.doEvents()
    out = []
    for deg in (0, -10, -20, -30, -40, -50, -60, -40, -20, 0):
        J("Crank FL").jointMotion.rotationValue = math.radians(deg); adsk.doEvents()
        out.append(f"crank {deg:4d} -> knee {math.degrees(J('Knee FL').jointMotion.rotationValue):6.1f}")
    open('/Users/jolie/Downloads/dumbo_build/log.txt','w').write("\n".join(out)); print("\n".join(out))
except Exception:
    open('/Users/jolie/Downloads/dumbo_build/log.txt','w').write(traceback.format_exc()); print(traceback.format_exc())

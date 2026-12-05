# fillet all edges of printed bodies (organic look, stress relief). Tries radii big->small per body.
exec(open('/Users/jolie/Downloads/dumbo_build/s3_lib.py').read())
try:
    try: PREF
    except NameError: PREF = ["Thigh", "Shank", "Crank", "Pushrod", "Pod cage", "Battery tray", "Electronics deck", "Caster housing"]
    SKIPB = ("pin", "HW ", "bearing", "horn", "knee washer", "knee spacer", "strap", "lock pin", "ball caster", "foot pad")
    res = {}
    for o in root.occurrences:
        if not o.component.name.startswith(tuple(PREF)): continue
        c = o.component
        for b in list(c.bRepBodies):
            if b.name.startswith(SKIPB): continue
            done = None
            for r in (1.5, 1.0, 0.6, 0.4):
                ec = adsk.core.ObjectCollection.create()
                for e in b.edges: ec.add(e)
                try:
                    fi = c.features.filletFeatures.createInput(); fi.addConstantRadiusEdgeSet(ec, V(r/10), True); fi.isRollingBallCorner = True
                    c.features.filletFeatures.add(fi); done = r; break
                except Exception: continue
            res[f"{c.name}/{b.name}"] = done
    ok = sum(1 for v in res.values() if v); log(f"filleted {ok}/{len(res)}", *[f"{k}: {v}" for k, v in res.items() if not v])
except Exception: log(traceback.format_exc())

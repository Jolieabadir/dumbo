import traceback
try:
    import adsk.core, adsk.fusion
    app = adsk.core.Application.get(); d = adsk.fusion.Design.cast(app.activeProduct); root = d.rootComponent
    KEEP = {"Caster arm": ("arm", "slide rod", "rod end", "ball caster", "slide pin"),
            "Caster housing": ("sleeve", "sleeve cap", "flange"),
            "Thigh": ("rail 0", "rail 1", "hip hub 0", "hip hub 1", "knee hub 0", "knee hub 1", "hip bridge", "knee axle", "knee stop", "pin hip", "pin knee"),
            "Shank": ("shank", "knee knuckle", "ankle", "foot pad", "pushrod lug", "lug axle", "pushrod hub", "pin pushrod"),
            "Crank": ("crank hub", "crank", "pin crank", "pin tip"), "Pushrod": ("pushrod",),
            "Chassis": ("spine frame",)}
    removed = []
    for o in root.occurrences:
        for pref, keep in KEEP.items():
            if o.component.name.startswith(pref):
                comp = o.component
                while True:
                    victim = None
                    for b in comp.bRepBodies:
                        try:
                            if b.name not in keep: victim = b; break
                        except Exception: continue
                    if victim is None: break
                    nm = victim.name
                    try: victim.deleteMe(); removed.append(f"{comp.name}/{nm}")
                    except Exception: victim.isLightBulbOn = False; removed.append(f"{comp.name}/{nm} (hidden)")
    # stray occurrences: the un-placed Pi copy and any old caster components
    for o in list(root.occurrences):
        n = o.component.name
        if n.startswith(("Caster slide", "Caster tentacle")) or (n.startswith("Raspberry Pi 4B (STEP)") and o.boundingBox.minPoint.y*10 < 100):
            removed.append(n); o.deleteMe()
    for o in root.occurrences:
        for b in o.component.bRepBodies:
            if b.name.startswith("pin ") or b.name == "slide pin": b.isLightBulbOn = False
    open('/Users/jolie/Downloads/dumbo_build/log.txt','w').write(f"removed {len(removed)}:\n" + "\n".join(removed)); print(len(removed), "removed")
except Exception:
    open('/Users/jolie/Downloads/dumbo_build/log.txt','w').write(traceback.format_exc()); print(traceback.format_exc())

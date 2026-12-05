# interference report among visible bodies of occurrences (excluding prefixes in SKIP). Optional ONLY=[prefixes]
exec(open('/Users/jolie/Downloads/dumbo_build/s3_lib.py').read())
try:
    try: SKIP
    except NameError: SKIP = ["Mantle", "Ear"]
    try: ONLY
    except NameError: ONLY = None
    ents = adsk.core.ObjectCollection.create(); names = {}
    for o in root.allOccurrences:
        n = o.component.name
        if not o.isLightBulbOn or n.startswith(tuple(SKIP)): continue
        if ONLY and not n.startswith(tuple(ONLY)): continue
        if o.component.occurrences.count: continue
        for b in o.bRepBodies:
            if b.isLightBulbOn and b.isSolid: ents.add(b)
    ii = d.createInterferenceInput(ents); ii.areCoincidentFacesIncluded = False
    res = d.analyzeInterference(ii)
    rows = []
    for r in res:
        try: vol = r.interferenceBody.volume*1000
        except Exception: vol = -1
        a = r.entityOne; b = r.entityTwo
        an = a.assemblyContext.component.name if a.assemblyContext else a.parentComponent.name
        bn = b.assemblyContext.component.name if b.assemblyContext else b.parentComponent.name
        if an == bn: continue
        rows.append((round(vol, 1), f"{an}/{a.name}  X  {bn}/{b.name}"))
    rows.sort(reverse=True)
    log(f"bodies {ents.count}, interferences {len(rows)}", *[f"{v} mm3  {s}" for v, s in rows[:80]])
except Exception: log(traceback.format_exc())

exec(open('/Users/jolie/Downloads/dumbo_build/s3_lib.py').read())
try:
    out = []
    for tag in ("L", "R"):
        o = comp_by_name(f"Ear fin {tag}"); c = o.component
        if any(f.name.startswith("s3 ear shell") for f in c.features.shellFeatures):
            out.append((tag, "already")); continue
        b = max([b for b in c.bRepBodies if b.isSolid], key=lambda b: b.volume)
        v0 = b.volume
        planar = [f for f in b.faces if f.geometry.surfaceType == adsk.core.SurfaceTypes.PlaneSurfaceType]
        root_face = min(planar, key=lambda f: abs(R(f.pointOnFace)[1]))       # face nearest the body centreline
        col = adsk.core.ObjectCollection.create(); col.add(root_face)
        si = c.features.shellFeatures.createInput(col, False); si.insideThickness = V(0.2)
        sf = c.features.shellFeatures.add(si); sf.name = f"s3 ear shell {tag}"
        b = max([b for b in c.bRepBodies if b.isSolid], key=lambda b: b.volume)
        out.append((tag, round(v0, 1), "->", round(b.volume, 1), "cm3"))
    log("ears", out)
except Exception: log(traceback.format_exc())

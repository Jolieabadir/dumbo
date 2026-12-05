# Export the v9 body parts as STL for Bambu Studio -> ~/Downloads/dumbo_print/body/
exec(open('/Users/jolie/Downloads/dumbo_build/s3_lib.py').read())
try:
    em = d.exportManager
    OUT = os.path.expanduser('~/Downloads/dumbo_print/body'); os.makedirs(OUT, exist_ok=True)
    done = []; missing = []
    def stl(body, fname):
        o = em.createSTLExportOptions(body, os.path.join(OUT, fname))
        o.meshRefinement = adsk.fusion.MeshRefinementSettings.MeshRefinementHigh; o.isBinaryFormat = True
        em.execute(o); done.append(fname)
    WANT = [(f"Corner {t}", "corner", f"corner_{t}_PETG.stl") for t in ("FL", "FR", "RL", "RR")] + \
           [(f"Pod cage {t}", "cage", f"pod_cage_{t}_PETG.stl") for t in ("FL", "FR", "RL", "RR")] + \
           [("Deck plate", "deck", "deck_plate_PETG.stl"), ("Splice plates", "splice 0", "splice_x2_PETG.stl"),
            ("Caster lock FL", "pull ring", "caster_pull_ring_x4_PETG.stl"), ("Caster lock FL", "retaining clip", "caster_clip_x4_PETG.stl")]
    for cname, bname, fname in WANT:
        occ = comp_by_name(cname)
        if not occ: missing.append(cname); continue
        bods = [b for b in occ.component.bRepBodies if b.name == bname]
        if not bods: missing.append(cname + "/" + bname); continue
        stl(bods[0], fname)
    # caster arms: arm sweep + slide rod + ball cup are separate bodies -> union a temp copy per arm
    sc = comp_by_name("_export scratch") or new_comp("_export scratch")
    for b in list(sc.component.bRepBodies): b.deleteMe()
    for t in ("FL", "FR", "RL", "RR"):
        occ = comp_by_name(f"Caster arm {t}")
        if not occ: missing.append(f"Caster arm {t}"); continue
        parts = [tmp.copy(b) for b in occ.component.bRepBodies if b.name in ("arm", "slide rod", "ball cup")]
        if len(parts) < 3: missing.append(f"Caster arm {t} bodies {len(parts)}"); continue
        u = union(parts[0], *parts[1:]); bb = put(sc.component, [(f"caster arm {t}", u)])[0]
        stl(bb, f"caster_arm_{t}_PETG.stl")
    sc.isLightBulbOn = False
    log("STL export -> " + OUT, *done, ("MISSING: " + ", ".join(missing)) if missing else "all found")
except Exception: log(traceback.format_exc())

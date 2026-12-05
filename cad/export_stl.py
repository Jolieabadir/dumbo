# Export the FL leg's printed bodies + a fit coupon as STL for Bambu Studio.
# Run from Fusion Text Commands (Py):  exec(open('/Users/jolie/Downloads/dumbo_build/export_stl.py').read())
# Output: ~/Downloads/dumbo_print/*.stl   Log: dumbo_build/log.txt
exec(open('/Users/jolie/Downloads/dumbo_build/s3_lib.py').read())
try:
    em = d.exportManager
    OUT = os.path.expanduser('~/Downloads/dumbo_print'); os.makedirs(OUT, exist_ok=True)
    done = []; missing = []
    def stl(body, fname):
        o = em.createSTLExportOptions(body, os.path.join(OUT, fname))
        o.meshRefinement = adsk.fusion.MeshRefinementSettings.MeshRefinementHigh
        o.isBinaryFormat = True
        em.execute(o); done.append(fname)
    # (component name, body name, output file)
    WANT = [
        ("Thigh FL",    "thigh",        "leg_thigh_PETG.stl"),
        ("Thigh FL",    "knee shim a",  "leg_knee_shim_PETG.stl"),
        ("Shank FL",    "shank",        "leg_shank_PETG.stl"),
        ("Shank FL",    "foot pad",     "leg_foot_pad_TPU.stl"),
        ("Crank FL",    "crank",        "leg_crank_PLA.stl"),
        ("Pushrod FL",  "pushrod",      "leg_pushrod_PLA.stl"),
        ("Pod cage FL", "cage",         "pod_cage_PETG.stl"),
    ]
    for cname, bname, fname in WANT:
        occ = comp_by_name(cname)
        if not occ: missing.append(cname); continue
        bods = [b for b in occ.component.bRepBodies if b.name == bname]
        if not bods: missing.append(cname + "/" + bname); continue
        stl(bods[0], fname)
    # ---- fit coupon: 60 x 24 x 6 mm slab, holes sized for the real hardware ----
    # row 1 (y=+6): MR83ZZ bearing seats 8.0 / 8.1 / 8.2 dia, 4 mm deep (pick the one that presses by hand)
    # row 2 (y=-6): M3 shoulder clearance 3.4 | 3 mm cross-pin 3.1 | M2 clearance 2.4 | M2 insert 3.2 | M2.5 insert 3.6
    cz0, cz1 = 0.0, 6.0
    cb = box(-30, 30, -12, 12, cz0, cz1)
    for i, dia in enumerate((8.0, 8.1, 8.2)):
        x = -20 + 20*i
        cut(cb, cyl((x, 6, cz1-4.0), dia/2, (x, 6, cz1+1)))          # blind seat 4 mm deep (bearing is 4 mm wide)
    for i, dia in enumerate((3.4, 3.1, 2.4, 3.2, 3.6)):
        x = -24 + 12*i
        cut(cb, cyl((x, -6, cz0-1), dia/2, (x, -6, cz1+1)))           # through holes
    cocc = comp_by_name("Fit coupon") or new_comp("Fit coupon")
    for b in list(cocc.component.bRepBodies): b.deleteMe()
    cbody = put(cocc.component, [("coupon", cb)])[0]
    stl(cbody, "fit_coupon_PETG.stl")
    cocc.isLightBulbOn = False
    msg = "STL export done -> " + OUT + "\n" + "\n".join(done) + ("\nMISSING: " + ", ".join(missing) if missing else "")
    log(msg)
except Exception:
    log(traceback.format_exc())

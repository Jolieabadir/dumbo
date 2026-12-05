# POSE = dict(hip={tag:deg}, crank={tag:deg}, caster=mm)  (crank: Astra command, 0 = rest, -60 = full lift)
exec(open('/Users/jolie/Downloads/dumbo_build/s3_lib.py').read())
try:
    def J(n):
        for j in root.asBuiltJoints:
            if j.name == n: return j
    P = dict(hip={}, crank={}, caster=0.0)
    try: P.update(POSE)
    except NameError: pass
    SGN = json.load(open(B + 'params.json')).get('JOINT_SIGN', {"hip": 1, "crank": 1})
    for t in ("FL", "FR", "RL", "RR"):
        jh = J(f"Hip {t}"); jc = J(f"Crank {t}"); js = J(f"Caster slide {t}")
        if jh: jh.jointMotion.rotationValue = math.radians(SGN['hip'] * P['hip'].get(t, 0.0))
        if jc: jc.jointMotion.rotationValue = math.radians(SGN['crank'] * P['crank'].get(t, 0.0))
        if js: js.jointMotion.slideValue = P['caster']/10.0
    adsk.doEvents(); app.activeViewport.refresh()
    # report foot heights so the sign convention can be checked
    out = []
    for t in ("FL", "FR", "RL", "RR"):
        s = comp_by_name(f"Shank {t}")
        if s:
            for b in s.bRepBodies:
                if b.name == "foot pad": out.append((t, round(R(b.boundingBox.minPoint)[2], 1)))
    log("pose", P, "foot pad min Z", out)
except Exception: log(traceback.format_exc())

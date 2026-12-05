# Mass budget + CoM. Printed parts: volume x effective PLA density; purchased parts: datasheet masses (spread over their bodies by volume).
exec(open('/Users/jolie/Downloads/dumbo_build/s3_lib.py').read())
try:
    RHO_PRINT = 1.24 * 0.55          # g/cm3: PLA 1.24 x ~55 % effective solid fraction (3 perimeters + 25 % gyroid infill on thin parts)
    RHO_PETG_SHELL = 1.27            # mantle printed solid (2 mm wall)
    RHO_STEEL = 7.85; RHO_BRASS = 8.5
    DATASHEET = {"HTD-35H servo": 64.0, "LiPo 3S 2200mAh": 138.0, "LiPo 3S 650mAh": 59.0, "Raspberry Pi 4B (STEP)": 46.0,
                 "BusLinker": 12.0, "5V regulator": 15.0}
    rows = []; tot = 0.0; mx = my = mz = 0.0; cat = {}
    def add(name, catg, m, c):
        global tot, mx, my, mz
        rows.append((name, catg, round(m, 1))); tot += m; mx += m*c[0]; my += m*c[1]; mz += m*c[2]; cat[catg] = cat.get(catg, 0) + m
    for o in root.occurrences:
        n = o.component.name
        if not o.isLightBulbOn and not n.startswith("Raspberry Pi 4B (STEP)"): continue
        if n == "Raspberry Pi 4B": continue
        ds = [k for k in DATASHEET if n.startswith(k)]
        bodies = [b for b in o.component.bRepBodies if b.isLightBulbOn and b.isSolid]
        if ds:
            pp = o.physicalProperties if not bodies else None
            bb = o.boundingBox; c = [(R(bb.minPoint)[i] + R(bb.maxPoint)[i])/2 for i in range(3)]
            add(n, "electronics/actuators", DATASHEET[ds[0]], c); continue
        for b in bodies:
            v = b.volume  # cm3
            p = b.physicalProperties.centerOfMass; c = R(p)
            bn = b.name
            if bn.startswith("pin ") or bn == "slide pin": continue
            if "SHCS" in bn or "shoulder" in bn or "washer" in bn or "nylock" in bn or bn.startswith("bearing") or bn in ("lock pin 3x32", "retaining clip") or bn.startswith("horn"):
                add(f"{n}/{bn}", "metal hardware", v*RHO_STEEL if not bn.startswith("horn") else v*2.7, c)
            elif bn == "ball caster": add(f"{n}/{bn}", "rubber/straps/cables", v*1.41, c)   # Delrin (POM) ball
            elif "insert" in bn: add(f"{n}/{bn}", "metal hardware", v*RHO_BRASS, c)
            elif n.startswith(("Mantle", "Ear")): add(f"{n}/{bn}", "shell (PETG)", v*RHO_PETG_SHELL, c)
            elif bn in ("foot pad",) or bn.startswith("strap") or bn.endswith("plug") or bn.endswith("lead"): add(f"{n}/{bn}", "rubber/straps/cables", v*1.2, c)
            else: add(f"{n}/{bn}", "printed structure (PLA)", v*RHO_PRINT, c)
    com = (mx/tot, my/tot, mz/tot)
    out = dict(total_g=round(tot, 1), com_script_frame=[round(x, 1) for x in com], com_above_ground_mm=round(com[2] - GROUND, 1),
               by_category={k: round(v, 1) for k, v in sorted(cat.items(), key=lambda kv: -kv[1])},
               assumptions=dict(RHO_PRINT=RHO_PRINT, RHO_PETG_SHELL=RHO_PETG_SHELL, datasheet=DATASHEET))
    json.dump(dict(summary=out, rows=sorted(rows, key=lambda r: -r[2])), open(B + 'mass.json', 'w'), indent=1)
    log(json.dumps(out, indent=1))
except Exception: log(traceback.format_exc())

# Places every fastener from holes.json: socket-head cap screws (+washer), heat-set inserts, nylock nuts, M3 shoulder bolts.
# Hardware on moving parts goes into the owning component (bodies prefixed "HW "); the rest into "Hardware <group>".
exec(open('/Users/jolie/Downloads/dumbo_build/s3_lib.py').read())
try:
    SPEC = {"M2":   dict(d=2.0, hd=3.8, hh=2.0, ins_od=3.6, ins_l=3.5, nut_af=4.0, nut_h=1.6, wd=5.0, wt=0.3),
            "M2.5": dict(d=2.5, hd=4.5, hh=2.5, ins_od=4.0, ins_l=4.0, nut_af=5.0, nut_h=2.0, wd=6.0, wt=0.5),
            "M3":   dict(d=3.0, hd=5.5, hh=3.0, ins_od=4.6, ins_l=4.0, nut_af=5.5, nut_h=2.4, wd=7.0, wt=0.5)}
    n = drop(["Hardware "])
    for o in root.allOccurrences:                      # old HW bodies inside owners
        c = o.component
        while True:
            v = None
            for b in c.bRepBodies:
                try:
                    if b.name.startswith("HW "): v = b; break
                except Exception: pass
            if v is None: break
            try: v.deleteMe()
            except Exception: v.name = "x"; v.isLightBulbOn = False
    H = holes_load(); summary = {}
    def add3(a, b, k): return tuple(a[i] + b[i]*k for i in range(3))
    def cnt(k): summary[k] = summary.get(k, 0) + 1
    def hexnut(c, ax, af, h):
        ref = (1,0,0) if abs(ax[0]) < 0.9 else (0,1,0)
        u = (ax[1]*ref[2]-ax[2]*ref[1], ax[2]*ref[0]-ax[0]*ref[2], ax[0]*ref[1]-ax[1]*ref[0]); nu = math.sqrt(sum(x*x for x in u)); u = tuple(x/nu for x in u)
        w = (ax[1]*u[2]-ax[2]*u[1], ax[2]*u[0]-ax[0]*u[2], ax[0]*u[1]-ax[1]*u[0])
        side = af/math.sqrt(3); out = None
        for k in range(3):
            t = math.radians(60*k); d1 = tuple(u[i]*math.cos(t) + w[i]*math.sin(t) for i in range(3)); d2 = tuple(-u[i]*math.sin(t) + w[i]*math.cos(t) for i in range(3))
            bx = obox(c, d1, d2, side, af, h); out = bx if out is None else union(out, bx)
        return out
    for grp, lst in H.items():
        by_owner = {}
        for k, hd in enumerate(lst):
            s = SPEC[hd["size"]]; p = tuple(hd["pos"]); a = tuple(hd["axis"]); na = math.sqrt(sum(x*x for x in a)); a = tuple(x/na for x in a)
            L = hd["length"]; kind = hd.get("kind", "shcs"); ow = hd.get("owner")
            items = by_owner.setdefault(ow, [])
            tag = f'{hd["size"]}x{L} {"shoulder bolt" if kind == "shoulder" else "SHCS"}'
            wt = s["wt"] if hd.get("washer", True) else 0.0
            if wt:
                items.append((f'{hd["size"]} washer #{grp}{k}', cut(cyl(p, s["wd"]/2, add3(p, a, -wt)), cyl(add3(p, a, 1), s["d"]/2, add3(p, a, -1))))); cnt(f'{hd["size"]} washer')
            hp = add3(p, a, -wt)
            items.append((f"{tag} #{grp}{k}", union(cyl(add3(hp, a, -s["hh"]), s["hd"]/2, hp), cyl(hp, s["d"]/2*0.98, add3(p, a, L))))); cnt(tag)
            if hd.get("insert"):
                ins = cut(cyl(add3(p, a, L - s["ins_l"] - 0.5), s["ins_od"]/2, add3(p, a, L - 0.5)), cyl(add3(p, a, L - s["ins_l"] - 1), s["d"]/2, add3(p, a, L)))
                items.append((f'{hd["size"]} heat-set insert #{grp}{k}', ins)); cnt(f'{hd["size"]} heat-set insert')
            if hd.get("nut"):
                c = add3(p, a, L - s["nut_h"]/2 - 0.3)
                nut = cut(hexnut(c, a, s["nut_af"], s["nut_h"]), cyl(add3(c, a, -2), s["d"]/2, add3(c, a, 2)))
                items.append((f'{hd["size"]} nylock nut #{grp}{k}', nut)); cnt(f'{hd["size"]} nylock nut')
        for ow, items in by_owner.items():
            if not items: continue
            oc = comp_by_name(ow) if ow else None
            if oc: put(oc.component, [("HW " + nm, tb) for nm, tb in items])
            else:
                o = new_comp(f"Hardware {grp}"); put(o.component, items)
                try: rigid(o)
                except Exception: pass
    json.dump(summary, open(B + 'hardware_summary.json', 'w'), indent=1)
    log(f"dropped {n}", json.dumps(summary))
except Exception: log(traceback.format_exc())

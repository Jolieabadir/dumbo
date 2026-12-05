exec(open('/Users/jolie/Downloads/dumbo_build/s3_lib.py').read())
try:
    lib = app.materialLibraries.itemByName("Fusion Appearance Library")
    cache = {}
    def find(*names):
        for n in names:
            if n in cache: return cache[n]
            try: a = lib.appearances.itemByName(n)
            except Exception: a = None
            if a: cache[n] = a; return a
        for n in names:
            for a in lib.appearances:
                if n.lower() in a.name.lower(): cache[n] = a; return a
    A = dict(clear=find("Plastic - Translucent Glossy (Blue)", "Plastic - Translucent"),
             white=find("Plastic - Matte (White)", "ABS (White)"), grey=find("Plastic - Matte (Gray)", "Plastic - Matte (Grey)", "ABS (Gray)"),
             black=find("Plastic - Matte (Black)", "ABS (Black)"), gloss_black=find("Plastic - Glossy (Black)", "Plastic - Matte (Black)"),
             rubber=find("Rubber - Soft", "Rubber"), steel=find("Steel - Satin", "Steel"), oxide=find("Steel - Black Oxide", "Paint - Metal Flake (Black)", "Steel - Satin"),
             brass=find("Brass - Satin", "Brass - Polished", "Brass"), alu=find("Aluminum - Anodized Glossy (Blue)", "Aluminum - Satin"),
             chrome=find("Chrome", "Steel - Polished"), red=find("Plastic - Glossy (Red)", "Paint - Enamel Glossy (Red)"),
             pcb=find("Paint - Enamel Glossy (Green)", "Plastic - Glossy (Green)"), coral=find("Plastic - Matte (Orange)", "Plastic - Glossy (Orange)"))
    def occ_app(o, a):
        if not a: return
        o.appearance = a
        for b in o.component.bRepBodies:
            try: b.appearance = a
            except Exception: pass
    for o in root.occurrences:
        n = o.component.name
        if n.startswith(("Mantle", "Ear")): occ_app(o, A['clear'])
        elif n.startswith(("Thigh", "Shank", "Crank", "Pushrod", "Caster arm", "Caster housing", "Chassis")): occ_app(o, A['white'])
        elif n.startswith(("Pod cage", "Battery tray", "Electronics deck")): occ_app(o, A['grey'])
        elif n.startswith(("LiPo",)): occ_app(o, A['gloss_black'])
        elif n.startswith(("Battery straps",)): occ_app(o, A['black'])
        elif n.startswith(("5V regulator",)): occ_app(o, A['pcb'])
        elif n.startswith(("BusLinker",)): occ_app(o, A['pcb'])
        elif n.startswith(("Hardware",)): occ_app(o, A['oxide'])
        elif n.startswith(("Caster lock",)): occ_app(o, A['steel'])
    for o in root.allOccurrences:
        for b in o.component.bRepBodies:
            nm = b.name
            a = None
            if nm.startswith("HW ") or "SHCS" in nm or "shoulder" in nm: a = A['oxide']
            if "insert" in nm: a = A['brass']
            if "washer" in nm or "nylock" in nm: a = A['steel']
            if nm.startswith("horn") or nm.startswith("HW horn"): a = A['alu']
            if nm.startswith("bearing"): a = A['chrome']
            if nm in ("foot pad", "XT60 plug", "XT30 plug"): a = A['rubber'] if nm == "foot pad" else A['coral']
            if nm == "ball caster": a = A['chrome']
            if nm == "pull ring": a = A['red']
            if nm.startswith("strap"): a = A['black']
            if nm in ("output spline", "output boss", "rear boss"): a = A['steel']
            if a:
                try: b.appearance = a
                except Exception: pass
    log("looks", {k: (v.name if v else None) for k, v in A.items()})
except Exception: log(traceback.format_exc())

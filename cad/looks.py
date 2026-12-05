import traceback
try:
    import adsk.core, adsk.fusion
    app = adsk.core.Application.get(); d = adsk.fusion.Design.cast(app.activeProduct); root = d.rootComponent
    lib = app.materialLibraries.itemByName("Fusion Appearance Library")
    def find(*names):
        for n in names:
            a = lib.appearances.itemByName(n)
            if a: return a
        for n in names:
            for a in lib.appearances:
                if n.lower() in a.name.lower(): return a
    clear = find("Plastic - Translucent Glossy (Blue)", "Glass - Light Color", "Plastic - Translucent")
    white = find("Plastic - Matte (White)", "ABS (White)", "Paint - Enamel Glossy (White)")
    black = find("Plastic - Matte (Black)", "ABS (Black)")
    rubber = find("Rubber - Soft", "Rubber")
    steel = find("Aluminum - Anodized Glossy (Grey)", "Steel - Satin")
    log = [f"appearances: {[a.name if a else None for a in (clear, white, black, rubber, steel)]}"]
    def paint(occ, app_):
        if app_ is None: return
        if occ.appearance is None or True:
            occ.appearance = app_
    for o in root.allOccurrences:
        n = o.component.name
        if n.startswith(("Mantle", "Ear")): paint(o, clear)
        elif n.startswith(("Thigh", "Shank", "Crank", "Pushrod", "Chassis", "Caster arm")): paint(o, white)
        elif n.startswith("LX-16A servo") and o.fullPathName.count('+') == 1: paint(o, black)
        elif n.startswith(("Battery", "BusLinker", "DC-DC")): paint(o, black)
    for o in root.allOccurrences:
        for b in o.component.bRepBodies:
            if b.name in ("foot pad", "ball caster") and rubber: b.appearance = rubber
    app.activeViewport.refresh()
    open('/Users/jolie/Downloads/dumbo_build/log.txt','w').write("\n".join(log)); print("\n".join(log))
except Exception:
    open('/Users/jolie/Downloads/dumbo_build/log.txt','w').write(traceback.format_exc()); print(traceback.format_exc())

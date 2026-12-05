import traceback
L='/Users/jolie/Downloads/dumbo_build/log.txt'
try:
    import adsk.core, adsk.fusion
    app=adsk.core.Application.get(); d=adsk.fusion.Design.cast(app.activeProduct); root=d.rootComponent
    GS=78.4
    def R(p): return (round(p.x*10,1), round(-p.z*10,1), round(p.y*10-GS,1))
    out=[]
    def bb(b):
        x=b.boundingBox; a=R(x.minPoint); c=R(x.maxPoint)
        return tuple(min(a[i],c[i]) for i in range(3)), tuple(max(a[i],c[i]) for i in range(3))
    for o in root.occurrences:
        n=o.component.name
        if n.startswith(("Thigh","Shank","Crank","Pushrod")) and not n.endswith("FL (2)"): continue
        for b in o.bRepBodies:
            try: out.append(f"{o.name} / {b.name} vis={b.isLightBulbOn} bb={bb(b)}")
            except Exception as e: out.append(f"{o.name}/{b.name} err {e}")
        for so in o.childOccurrences:
            try:
                x=so.boundingBox; out.append(f"{o.name} >> {so.name} bb={R(x.minPoint)} {R(x.maxPoint)}")
            except Exception as e: out.append(f"{so.name} err {e}")
    for b in root.bRepBodies: out.append(f"ROOT {b.name} bb={bb(b)}")
    open(L,'w').write("\n".join(out))
except Exception: open(L,'w').write(traceback.format_exc())

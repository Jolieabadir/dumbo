import traceback
L='/Users/jolie/Downloads/dumbo_build/log.txt'
try:
    import adsk.core, adsk.fusion
    app=adsk.core.Application.get(); d=adsk.fusion.Design.cast(app.activeProduct); root=d.rootComponent
    out=[f"doc={app.activeDocument.name} ver={app.activeDocument.dataFile.versionNumber if app.activeDocument.dataFile else None} mode={d.designType}"]
    for o in root.occurrences:
        c=o.component
        try: m=c.physicalProperties.mass
        except: m=-1
        out.append(f"{o.name} | bodies={c.bRepBodies.count} occ={c.occurrences.count} vis={o.isLightBulbOn} massg={m*1000:.0f}")
    out.append(f"joints={root.joints.count} asbuilt={root.asBuiltJoints.count} timeline={d.timeline.count}")
    open(L,'w').write("\n".join(out))
except Exception: open(L,'w').write(traceback.format_exc())

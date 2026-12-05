import traceback
try:
    import adsk.core, adsk.fusion, os
    app = adsk.core.Application.get(); d = adsk.fusion.Design.cast(app.activeProduct); root = d.rootComponent
    em = d.exportManager; out = os.path.expanduser("~/Downloads/dumbo_renders")
    th = [o for o in root.occurrences if o.component.name.startswith("Thigh FL")][0]
    o1 = em.createSTEPExportOptions(os.path.join(out, "Dumbo_fork_thigh_LX16A.step"), th.component); em.execute(o1)
    o2 = em.createSTEPExportOptions(os.path.join(out, "Dumbo_full_assembly.step"), root); em.execute(o2)
    o3 = em.createFusionArchiveExportOptions(os.path.join(out, "Dumbo.f3d"), root); em.execute(o3)
    open('/Users/jolie/Downloads/dumbo_build/log.txt','w').write("exports done"); print("exports done")
except Exception:
    open('/Users/jolie/Downloads/dumbo_build/log.txt','w').write(traceback.format_exc()); print(traceback.format_exc())

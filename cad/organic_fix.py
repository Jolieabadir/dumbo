import adsk.core, adsk.fusion, traceback
exec(open('/Users/jolie/Downloads/dumbo_build/organic.py').read().split('log = []')[0])   # reuse helpers only
log = []
try:
    for o in list(root.occurrences):
        if o.component.name.startswith("Caster tentacle") or o.component.name.startswith("Ear fin"):
            o.deleteMe()
    GROUND = -78.4                     # ground height in the build-script frame
    for fx, fy, tag in ((1,1,"FL"),(1,-1,"FR"),(-1,1,"RL"),(-1,-1,"RR")):
        c = new_comp(f"Caster tentacle {tag}")
        p0 = (fx*120, fy*80, 54)
        p1 = (fx*205, fy*175, 30)
        p2 = (fx*150, fy*130, GROUND+10)
        pts = bezier(p0, p1, p2, 26)
        radii = [7.0 - 3.0*i/26 for i in range(27)]
        sphere_chain(c.component, pts, radii, "tentacle")
        bf = c.component.features.baseFeatures.add(); bf.startEdit()
        try:
            b = c.component.bRepBodies.add(tmp.createSphere(W(*p2), mm(10)), bf); b.name = "ball caster"
        finally: bf.finishEdit()
    log.append("casters ok")
    for fy, tag in ((1, "L"), (-1, "R")):
        e = new_comp(f"Ear fin {tag}"); ec = e.component; ps = []
        for y, cx, cz, ax, bz in ((fy*90, -10, 200, 60, 34), (fy*170, -30, 228, 48, 26), (fy*245, -50, 248, 24, 12)):
            s = ec.sketches.add(plane_side(ec, y)); ps.append(ellipse_on(s, cx,y,cz, cx+ax,y,cz, cx,y,cz+bz))
        loft(ec, ps, "ear")
    log.append("ears ok")
except Exception:
    log.append(traceback.format_exc())
print("\n".join(log))

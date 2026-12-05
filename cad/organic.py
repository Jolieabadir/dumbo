# Adds organic parts to the CURRENT Dumbo design: elliptical spine frame, curled caster tentacles, mantle skin + ear fins.
import adsk.core, adsk.fusion, traceback, math
app = adsk.core.Application.get(); d = adsk.fusion.Design.cast(app.activeProduct); root = d.rootComponent
tmp = adsk.fusion.TemporaryBRepManager.get()
V = adsk.core.ValueInput.createByReal
def mm(v): return v/10.0
GS = 78.4                         # ground shift used by the build script (mm)
def W(x, y, z):                   # robot frame (x fwd, y left, z up) -> Fusion Y-up world, cm
    return adsk.core.Point3D.create(mm(x), mm(z+GS), mm(-y))
def occ(name):
    for o in root.occurrences:
        if o.component.name == name: return o
def new_comp(name):
    o = root.occurrences.addNewComponent(adsk.core.Matrix3D.create()); o.component.name = name; return o
def plane_at_height(comp, z):      # horizontal plane at robot height z
    pi = comp.constructionPlanes.createInput(); pi.setByOffset(root.xZConstructionPlane, V(mm(z+GS))); return comp.constructionPlanes.add(pi)
def plane_side(comp, y):           # vertical plane (normal = robot Y) at robot y
    pi = comp.constructionPlanes.createInput(); pi.setByOffset(root.xYConstructionPlane, V(mm(-y))); return comp.constructionPlanes.add(pi)
def ellipse_on(sketch, cx, cy, cz, ax, ay, az, bx, by, bz):
    c = sketch.modelToSketchSpace(W(cx,cy,cz)); a = sketch.modelToSketchSpace(W(ax,ay,az)); b = sketch.modelToSketchSpace(W(bx,by,bz))
    sketch.sketchCurves.sketchEllipses.add(c, a, b); return sketch.profiles.item(0)
def loft(comp, profiles, name):
    li = comp.features.loftFeatures.createInput(adsk.fusion.FeatureOperations.NewBodyFeatureOperation)
    for p in profiles: li.loftSections.add(p)
    li.isSolid = True
    f = comp.features.loftFeatures.add(li); f.bodies.item(0).name = name; return f.bodies.item(0)
def shell_bottom(comp, body, t):
    faces = [f for f in body.faces if f.geometry.surfaceType == adsk.core.SurfaceTypes.PlaneSurfaceType]
    bottom = min(faces, key=lambda f: f.boundingBox.minPoint.y)
    col = adsk.core.ObjectCollection.create(); col.add(bottom)
    si = comp.features.shellFeatures.createInput(col, False); si.insideThickness = V(mm(t)); comp.features.shellFeatures.add(si)
def sphere_chain(comp, pts, radii, name):
    bf = comp.features.baseFeatures.add(); bf.startEdit()
    try:
        for i, (p, r) in enumerate(zip(pts, radii)):
            b = comp.bRepBodies.add(tmp.createSphere(W(*p), mm(r)), bf); b.name = f"{name} {i:02d}"
    finally:
        bf.finishEdit()
def bezier(p0, p1, p2, n):
    out = []
    for i in range(n+1):
        t = i/n; u = 1-t
        out.append(tuple(u*u*a + 2*u*t*b + t*t*c for a, b, c in zip(p0, p1, p2)))
    return out
log = []
try:
    # ---------- 1. endoskeleton: elliptical spine frame replaces the rectangular plate ----------
    ch = occ("Chassis")
    old = [b for b in ch.component.bRepBodies if b.name == "chassis plate"]
    for b in old:
        try: b.deleteMe()
        except Exception: b.isLightBulbOn = False
    sk = ch.component.sketches.add(plane_at_height(ch.component, 52.0))
    prof = ellipse_on(sk, 0,0,52, 145,0,52, 0,100,52)     # 290 x 200 mm ellipse
    ei = ch.component.features.extrudeFeatures.createInput(prof, adsk.fusion.FeatureOperations.NewBodyFeatureOperation)
    ei.setDistanceExtent(False, V(mm(4.0)))
    ef = ch.component.features.extrudeFeatures.add(ei); ef.bodies.item(0).name = "spine frame"
    log.append("spine frame ok")
    # ---------- 2. curled caster tentacles ----------
    for o in list(root.occurrences):
        if o.component.name.startswith("Caster arm"):
            o.deleteMe()
    for fx, fy, tag in ((1,1,"FL"),(1,-1,"FR"),(-1,1,"RL"),(-1,-1,"RR")):
        c = new_comp(f"Caster tentacle {tag}")
        p0 = (fx*120, fy*80, 56)              # root on the frame edge
        p1 = (fx*195, fy*165, 45)             # sweeps outward, level
        p2 = (fx*150, fy*130, 10)             # curls back in and down to the ball
        pts = bezier(p0, p1, p2, 22)
        radii = [6.5 - 2.5*i/22 for i in range(23)]
        sphere_chain(c.component, pts, radii, "tentacle")
        bf = c.component.features.baseFeatures.add(); bf.startEdit()
        try:
            b = c.component.bRepBodies.add(tmp.createSphere(W(*p2), mm(10)), bf); b.name = "ball caster"
        finally: bf.finishEdit()
    log.append("caster tentacles ok")
    # ---------- 3. mantle skin (hollow lofted dome) ----------
    m = new_comp("Mantle skin")
    mc = m.component
    profs = []
    for z, ax, by in ((112, 165, 130), (150, 168, 132), (200, 140, 110), (240, 85, 70), (262, 25, 20)):
        s = mc.sketches.add(plane_at_height(mc, z)); profs.append(ellipse_on(s, 0,0,z, ax,0,z, 0,by,z))
    dome = loft(mc, profs, "mantle")
    shell_bottom(mc, dome, 2.0)
    log.append("mantle ok")
    # ---------- 4. ear fins ----------
    for fy, tag in ((1, "L"), (-1, "R")):
        e = new_comp(f"Ear fin {tag}"); ec = e.component; ps = []
        for y, cx, cz, ax, bz in ((fy*140, -20, 215, 55, 32), (fy*205, -35, 250, 45, 26), (fy*250, -45, 275, 22, 12)):
            s = ec.sketches.add(plane_side(ec, y)); ps.append(ellipse_on(s, cx,y,cz, cx+ax,y,cz, cx,y,cz+bz))
        loft(ec, ps, "ear")
    log.append("ears ok")
except Exception:
    log.append(traceback.format_exc())
print("\n".join(log))

import adsk.core, adsk.fusion
app = adsk.core.Application.get(); d = adsk.fusion.Design.cast(app.activeProduct); root = d.rootComponent
pi = root.constructionPlanes.createInput(); pi.setByOffset(root.xZConstructionPlane, adsk.core.ValueInput.createByReal(1.0))
p = root.constructionPlanes.add(pi); o = p.geometry.origin; n = p.geometry.normal
print("XZ offset +1 -> origin", o.x, o.y, o.z, "normal", n.x, n.y, n.z)
pi2 = root.constructionPlanes.createInput(); pi2.setByOffset(root.xYConstructionPlane, adsk.core.ValueInput.createByReal(1.0))
p2 = root.constructionPlanes.add(pi2); o2 = p2.geometry.origin; n2 = p2.geometry.normal
print("XY offset +1 -> origin", o2.x, o2.y, o2.z, "normal", n2.x, n2.y, n2.z)
s = root.sketches.add(p); q = s.modelToSketchSpace(adsk.core.Point3D.create(2, 1, 3)); print("world(2,1,3)->sketch", q.x, q.y, q.z)
s.deleteMe(); p.deleteMe(); p2.deleteMe()
print("chassis bodies:", [b.name for o in root.occurrences if o.component.name=="Chassis" for b in o.component.bRepBodies][:3])

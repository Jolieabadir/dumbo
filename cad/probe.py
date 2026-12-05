import adsk.core, adsk.fusion, traceback
app = adsk.core.Application.get()
d = adsk.fusion.Design.cast(app.activeProduct)
root = d.rootComponent
def occ(name):
    for o in root.occurrences:
        if o.component.name == name: return o
thigh = occ("Thigh FL"); chassis = occ("Chassis")
pin = [b for b in thigh.component.bRepBodies if b.name == "pin hip"][0]
face = [f for f in pin.faces if f.geometry.surfaceType == adsk.core.SurfaceTypes.CylinderSurfaceType][0]
try:
    fp = face.createForAssemblyContext(thigh)
    geo = adsk.fusion.JointGeometry.createByNonPlanarFace(fp, adsk.fusion.JointKeyPointTypes.CenterKeyPoint)
    inp = root.asBuiltJoints.createInput(thigh, chassis, geo)
    inp.setAsRevoluteJointMotion(adsk.fusion.JointDirections.ZJointDirection)
    j = root.asBuiltJoints.add(inp)
    print("OK", j.name)
except Exception:
    print(traceback.format_exc())

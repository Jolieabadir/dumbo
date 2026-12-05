# Adds the 20 leg joints to the CURRENT Dumbo design (run from Text Commands, Py mode)
import adsk.core, adsk.fusion, traceback, math
app = adsk.core.Application.get()
d = adsk.fusion.Design.cast(app.activeProduct)
root = d.rootComponent
def occ(name):
    for o in root.occurrences:
        if o.component.name == name: return o
def body(o, name):
    return [b for b in o.component.bRepBodies if b.name == name][0]
def rev(pin_occ, pin_name, other, limit, jname):
    pin = body(pin_occ, pin_name)
    face = [f for f in pin.faces if f.geometry.surfaceType == adsk.core.SurfaceTypes.CylinderSurfaceType][0]
    geo = adsk.fusion.JointGeometry.createByNonPlanarFace(face.createForAssemblyContext(pin_occ), adsk.fusion.JointKeyPointTypes.MiddleKeyPoint)
    inp = root.asBuiltJoints.createInput(pin_occ, other, geo)
    inp.setAsRevoluteJointMotion(adsk.fusion.JointDirections.ZAxisJointDirection)
    j = root.asBuiltJoints.add(inp); j.name = jname
    if limit:
        L = j.jointMotion.rotationLimits
        L.isMinimumValueEnabled = True; L.minimumValue = -math.radians(limit)
        L.isMaximumValueEnabled = True; L.maximumValue = math.radians(limit)
    return j
chassis = occ("Chassis"); n = 0; errs = []
for tag in ("FL", "FR", "RL", "RR"):
    th, sh, cr, rod = occ(f"Thigh {tag}"), occ(f"Shank {tag}"), occ(f"Crank {tag}"), occ(f"Pushrod {tag}")
    for args in ((th, "pin hip", chassis, 30, f"Hip {tag}"), (th, "pin knee", sh, None, f"Knee {tag}"),
                 (cr, "pin crank", chassis, 60, f"Crank {tag}"), (cr, "pin tip", rod, None, f"Crank tip {tag}"),
                 (sh, "pin pushrod", rod, None, f"Pushrod {tag}")):
        try:
            rev(*args); n += 1
        except Exception as e:
            errs.append(f"{args[4]}: {e}")
print(f"{n} joints created"); print("\n".join(errs))

# Shared helpers for Step 3 scripts. exec() this first. Robot "script frame": mm, X fwd, Y left, Z up (ground at Z=-78.4).
import adsk.core, adsk.fusion, math, json, os, traceback
app = adsk.core.Application.get(); d = adsk.fusion.Design.cast(app.activeProduct); root = d.rootComponent
tmp = adsk.fusion.TemporaryBRepManager.get(); V = adsk.core.ValueInput.createByReal
B = '/Users/jolie/Downloads/dumbo_build/'; LOG = B + 'log.txt'
GS = 78.4; GROUND = -78.4; FT, FB = 56.0, 52.0
def W(x, y, z): return adsk.core.Point3D.create(x/10, (z+GS)/10, -y/10)
def R(p): return (p.x*10, -p.z*10, p.y*10-GS)
def cyl(p1, r1, p2, r2=None): return tmp.createCylinderOrCone(W(*p1), r1/10, W(*p2), (r2 if r2 is not None else r1)/10)
def sph(p, r): return tmp.createSphere(W(*p), r/10)
def box(x0, x1, y0, y1, z0, z1):
    c = W((x0+x1)/2, (y0+y1)/2, (z0+z1)/2)
    obb = adsk.core.OrientedBoundingBox3D.create(c, adsk.core.Vector3D.create(1,0,0), adsk.core.Vector3D.create(0,1,0), abs(x1-x0)/10, abs(z1-z0)/10, abs(y1-y0)/10)
    return tmp.createBox(obb)
def obox(c, ax_l, ax_w, l, w, h):
    """oriented box: centre c (robot), ax_l/ax_w unit vectors in ROBOT frame, sizes mm (h along ax_l x ax_w)"""
    def vec(a): return adsk.core.Vector3D.create(a[0], a[2], -a[1])
    obb = adsk.core.OrientedBoundingBox3D.create(W(*c), vec(ax_l), vec(ax_w), l/10, w/10, h/10)
    return tmp.createBox(obb)
def union(a, *bs):
    for b in bs: tmp.booleanOperation(a, b, adsk.fusion.BooleanTypes.UnionBooleanType)
    return a
def cut(a, *bs):
    for b in bs: tmp.booleanOperation(a, b, adsk.fusion.BooleanTypes.DifferenceBooleanType)
    return a
def comp_by_name(name):
    for o in root.occurrences:
        if o.component.name == name: return o
def new_comp(name, parent=None):
    parent = parent or root
    o = parent.occurrences.addNewComponent(adsk.core.Matrix3D.create()); o.component.name = name; return o
def drop(prefixes):
    n = 0
    for o in list(root.occurrences):
        if o.component.name.startswith(tuple(prefixes)): o.deleteMe(); n += 1
    return n
def put(comp, bodies):
    """bodies: list of (name, tempbody). Adds in one base feature."""
    bf = comp.features.baseFeatures.add(); bf.startEdit(); out = []
    try:
        for nm, tb in bodies:
            b = comp.bRepBodies.add(tb, bf); b.name = nm; out.append(b)
    finally: bf.finishEdit()
    return out
def rigid(occ, to=None):
    to = to or comp_by_name("Chassis")
    ri = root.asBuiltJoints.createInput(occ, to, None); ri.setAsRigidJointMotion(); j = root.asBuiltJoints.add(ri); j.name = occ.component.name + " mount"; return j
# hole registry: every fastener hole goes here; v8_hardware reads it
HJ = B + 'holes.json'
def holes_load():
    try: return json.load(open(HJ))
    except Exception: return {}
def holes_set(group, lst):
    h = holes_load(); h[group] = lst; json.dump(h, open(HJ, 'w'), indent=1)
def log(*a):
    open(LOG, 'w').write("\n".join(str(x) for x in a)); print(*a)

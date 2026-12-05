import traceback
try:
    import adsk.core, adsk.fusion
    app = adsk.core.Application.get(); d = adsk.fusion.Design.cast(app.activeProduct); root = d.rootComponent
    def dc(bb):
        mn, mx = bb.minPoint, bb.maxPoint
        return [mx.x-mn.x, mx.y-mn.y, mx.z-mn.z], [(mn.x+mx.x)/2, (mn.y+mx.y)/2, (mn.z+mx.z)/2]
    hip_y = None
    for o in root.occurrences:
        if o.component.name.startswith("Thigh "):
            pin = [b for b in o.component.bRepBodies if b.name == "pin hip"][0]; hip_y = dc(pin.boundingBox)[1][1]; break
    targets = []
    for fx in (1,-1):
        for fy in (1,-1):
            for x in (fx*85.0, fx*55.0):
                targets.append([x/10, hip_y + 1.25, -fy*72.85/10])   # world cm; shaft dir = sign(-fy) outward
    servos = [o for o in root.allOccurrences if o.component.name.startswith('LX-16A servo') and o.fullPathName.count('+') == 1]
    log = [f"{len(servos)} servo occurrences, hip_y {hip_y*10:.1f}"]
    for o, tgt in zip(servos, targets):
        dims, c = dc(o.boundingBox)
        # shaft axis is world Z for every copy; body centre = bbox centre shifted back by half the gear toward the body
        out = 1.0 if tgt[2] > 0 else -1.0
        gear = dims[2] - 2.9
        want = [tgt[0], tgt[1], tgt[2] + out*gear/2]
        delta = [want[i]-c[i] for i in range(3)]
        T = o.transform.copy(); tr = T.translation; tr.x += delta[0]; tr.y += delta[1]; tr.z += delta[2]; T.translation = tr; o.transform = T
        log.append(f"moved by {[round(v*10,1) for v in delta]} mm; z extent {round(dims[2]*10,1)}")
    open('/Users/jolie/Downloads/dumbo_build/log.txt','w').write("\n".join(log)); print("\n".join(log))
except Exception:
    open('/Users/jolie/Downloads/dumbo_build/log.txt','w').write(traceback.format_exc()); print(traceback.format_exc())

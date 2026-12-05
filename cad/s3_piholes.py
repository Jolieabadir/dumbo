exec(open('/Users/jolie/Downloads/dumbo_build/s3_lib.py').read())
try:
    keep = comp_by_name("Raspberry Pi 4B (STEP)")
    occs = [keep] + [o for o in keep.childOccurrences] 
    allo = list(occs)
    i = 0
    while i < len(allo):
        allo += [c for c in allo[i].childOccurrences if c not in allo]; i += 1
    holes = []; pcb = None
    for o in allo:
        for b in o.bRepBodies:
            bb = b.boundingBox; d = [abs(R(bb.maxPoint)[k]-R(bb.minPoint)[k]) for k in range(3)]
            if d[0] > 80 and d[1] > 50 and d[2] < 2.5: pcb = (b.name, R(bb.minPoint), R(bb.maxPoint))
            for f in b.faces:
                g = f.geometry
                if g.surfaceType == adsk.core.SurfaceTypes.CylinderSurfaceType and 1.2 < g.radius*10 < 1.6:
                    c = R(f.pointOnFace); holes.append((c[0], c[1], c[2], g.radius*20))
    cl = []
    for x, y, z, dd in holes:
        for c in cl:
            if abs(c[0]-x) < 4 and abs(c[1]-y) < 4: c[3].append((x, y)); break
        else: cl.append([x, y, z, [(x, y)]])
    cent = [[round(sum(p[0] for p in c[3])/len(c[3]), 1), round(sum(p[1] for p in c[3])/len(c[3]), 1)] for c in cl]
    P = json.load(open(B + 'params.json'))
    if len(cent) == 4: P['PI_HOLES'] = cent; json.dump(P, open(B + 'params.json', 'w'), indent=1)
    log("occ", len(allo), "pcb", pcb, "holes", cent, "zs", sorted(set(round(h[2]) for h in holes)))
except Exception: log(traceback.format_exc())

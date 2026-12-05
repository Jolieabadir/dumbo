import numpy as np, trimesh, shapely.geometry as sg, sys
from frame_common import *
def L(p):
    m = trimesh.load(p); v = m.vertices.copy(); m.vertices = np.c_[v[:,0], -v[:,2], v[:,1]-78.4]; return m
for p in sys.argv[1:]:
    m = L(p); s = m.section(plane_origin=[0,0,54], plane_normal=[0,0,1]); p2, _ = s.to_2D(to_2D=np.eye(4))
    polys = p2.polygons_full; print(p.split('/')[-1], 'pieces', len(polys))
    P = max(polys, key=lambda q: q.area); fp = flange_pts(1,1)
    for q, nm in [(fp[0],'crank foot'),(fp[1],'hip foot'),((38,62),'deck 38,62'),((20,62),'deck 20,62'),((69,4),'deck 69,4'),((92,5),'splice92'),((110,5),'splice110'),(mantle_pt(1,1),'mantle')]:
        pt = sg.Point(q)
        others = [r for r in [P.exterior] + list(P.interiors) if r.distance(pt) > 1.8]   # boundaries other than the hole itself
        own = [r for r in P.interiors if r.distance(pt) <= 1.8]
        if not own: continue
        print(f'   {nm:11s} wall {min(r.distance(pt) for r in others) - 1.7:4.1f} mm')

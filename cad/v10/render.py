import numpy as np, trimesh, matplotlib, sys; matplotlib.use('Agg'); import matplotlib.pyplot as plt
from mpl_toolkits.mplot3d.art3d import Poly3DCollection
def render(glb, png, views, title):
    sc = trimesh.load(glb)
    tris, cols = [], []
    for name, g in sc.geometry.items():
        Tm = sc.graph.get(name)[0] if name in sc.graph.nodes else np.eye(4)
        g = g.copy(); 
        try: g.apply_transform(sc.graph[sc.graph.nodes_geometry[[sc.graph[n][1] for n in sc.graph.nodes_geometry].index(name)]][0])
        except Exception: pass
        fc = g.visual.face_colors[:, :4]/255.0
        tris.append(g.vertices[g.faces]); cols.append(fc)
    tris = np.vstack(tris); cols = np.vstack(cols)
    n = np.cross(tris[:,1]-tris[:,0], tris[:,2]-tris[:,0]); n /= (np.linalg.norm(n, axis=1, keepdims=True) + 1e-12)
    fig = plt.figure(figsize=(7*len(views), 6.5))
    for i, (el, az, sub) in enumerate(views):
        ax = fig.add_subplot(1, len(views), i+1, projection='3d')
        a, e = np.radians(az), np.radians(el)
        cam = np.array([np.cos(e)*np.cos(a), np.cos(e)*np.sin(a), np.sin(e)])
        ld = cam + np.array([0.2, 0.3, 0.6]); ld /= np.linalg.norm(ld)
        sh = 0.35 + 0.65*np.abs(n @ ld)
        c = cols.copy(); c[:, :3] *= sh[:, None]
        depth = tris.mean(1) @ cam; o = np.argsort(depth)
        pc = Poly3DCollection(tris[o], facecolors=c[o], edgecolors='none', linewidths=0); ax.add_collection3d(pc)
        ax.plot([-200, 200, 200, -200, -200], [-140, -140, 140, 140, -140], [-78.4]*5, color='0.75', lw=0.8)
        ax.set_xlim(-190, 190); ax.set_ylim(-190, 190); ax.set_zlim(-140, 160); ax.set_box_aspect((1, 1, 0.79))
        ax.view_init(elev=el, azim=az); ax.set_axis_off(); ax.set_title(sub, fontsize=12)
    fig.suptitle(title, fontsize=14); plt.tight_layout(); plt.savefig(png, dpi=80)
if __name__ == '__main__':
    render(sys.argv[1], sys.argv[2], [(22, -60, 'front-left, from above'), (-12, -30, 'front-left, from below'), (0, -90, 'side')], sys.argv[3])

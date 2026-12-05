"""Whole robot on the CURRENT v9 frame with the bolt-on fold-down casters (Nov 5)."""
import numpy as np, trimesh, os
from assembly import *          # legs, cages, clamps, colours, helpers
import caster_v9 as CV
OUT = '/home/claude/dumbo_v9c/view'; os.makedirs(OUT, exist_ok=True)
U = '/mnt/user-data/uploads/Downloads/'
COL.update(bracket=(70, 140, 255, 255), tarm=(255, 170, 40, 255))
def build_v9(mode, crk):
    sc = trimesh.Scene(); raised = (mode == 'walk')
    for fx, fy, tag in LEGS:
        sc.add_geometry(tmc(L(U + f'dumbo_print/body/corner_{tag}_PETG.stl'), COL['frame']), node_name=f'frame corner {tag}')
        sc.add_geometry(tmc(L(U + f'dumbo_print/body/pod_cage_{tag}_PETG.stl'), COL['cage']), node_name=f'pod cage {tag}')
        sc.add_geometry(tmc(clamp_body(fx, fy), COL['clamp']), node_name=f'cage clamp {tag}')
        ps = pose(0.0, crk)
        for nm, m, key in (('thigh', thigh, 'thigh'), ('shank', shank, 'shank'), ('foot pad', foot, 'shank'), ('crank', crank, 'crank'), ('pushrod', pushrod, 'rod')):
            sc.add_geometry(tmc(to_world(m, fx, fy, ps[key]), COL[nm.split()[0]]), node_name=f'{nm} {tag}')
        sc.add_geometry(tmc(to_world(servos, fx, fy), COL['servo']), node_name=f'servos {tag}')
        sc.add_geometry(tmc(to_world(lcyl(H0, 10, -8.5, -3), fx, fy, ps['thigh']) + to_world(lcyl(Cc, 10, -8.5, -3), fx, fy, ps['crank']), COL['horn']), node_name=f'horns {tag}')
    for end, nm in ((1, 'front'), (-1, 'rear')):
        b, a, balls = CV.parts(end, raised)
        sc.add_geometry(tmc(b, COL['bracket']), node_name=f'caster bracket {nm}')
        sc.add_geometry(tmc(a, COL['tarm']), node_name=f'caster arm {nm}')
        sc.add_geometry(tmc(balls, COL['ball']), node_name=f'caster balls {nm}')
    sc.add_geometry(tmc(L(U + 'dumbo_print/body/deck_plate_PETG.stl'), COL['deck']), node_name='deck plate')
    sc.export(f'{OUT}/{mode}.glb'); return sc
for mode, crk in (('walk', -38.0), ('roll', -60.0)): build_v9(mode, crk)
# extras: leg sweep only
import trimesh as tm
x = tm.load('/home/claude/dumbo_v10/view/extras.glb'); sc = tm.Scene()
for n, g in x.geometry.items():
    if 'sweep' in n: sc.add_geometry(g, node_name=n)
sc.export(f'{OUT}/extras.glb'); print('ok')

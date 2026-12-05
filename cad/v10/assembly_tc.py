import numpy as np, trimesh, os
from assembly import *
import tube_caster as T
OUT = '/home/claude/dumbo_tc'; os.makedirs(OUT, exist_ok=True)
U = '/mnt/user-data/uploads/Downloads/'
COL.update(tarm=(255, 170, 40, 255), ring=(70, 140, 255, 255))
def build(mode, crk):
    sc = trimesh.Scene(); raised = (mode == 'walk')
    for fx, fy, tag in LEGS:
        sc.add_geometry(tmc(L(U + f'dumbo_print/body/corner_{tag}_PETG.stl'), COL['frame']), node_name=f'frame corner {tag}')
        sc.add_geometry(tmc(L(U + f'dumbo_print/body/pod_cage_{tag}_PETG.stl'), COL['cage']), node_name=f'pod cage {tag}')
        sc.add_geometry(tmc(clamp_body(fx, fy), COL['clamp']), node_name=f'cage clamp {tag}')
        ps = pose(15.0, crk)
        for nm, m, key in (('thigh', thigh, 'thigh'), ('shank', shank, 'shank'), ('foot pad', foot, 'shank'), ('crank', crank, 'crank'), ('pushrod', pushrod, 'rod')):
            sc.add_geometry(tmc(to_world(m, fx, fy, ps[key]), COL[nm.split()[0]]), node_name=f'{nm} {tag}')
        sc.add_geometry(tmc(to_world(servos, fx, fy), COL['servo']), node_name=f'servos {tag}')
        a, p, b = T.parts(fx, fy, raised)
        sc.add_geometry(tmc(a, COL['tarm']), node_name=f'caster rod+arm {tag}')
        sc.add_geometry(tmc(p, COL['ring']), node_name=f'caster ring {tag}')
        sc.add_geometry(tmc(b, COL['ball']), node_name=f'caster ball {tag}')
    sc.add_geometry(tmc(L(U + 'dumbo_print/body/deck_plate_PETG.stl'), COL['deck']), node_name='deck plate')
    sc.export(f'{OUT}/{mode}.glb')
for mode, crk in (('walk', 10.0), ('roll', -10.0)): build(mode, crk)
print('ok')

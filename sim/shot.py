import sys, imageio, numpy as np
from dumbo_sim import *
shell = '--noshell' not in sys.argv
d = Dumbo(shell=shell)
for _ in range(400): d.step(record=False)
print('mass', d.mass, 'com', d.com().round(4), 'base z', p.getBasePositionAndOrientation(d.rob)[0])
for k,(yaw,pitch) in enumerate([(40,-18),(90,-5),(0,-5),(40,-60)]):
    imageio.imwrite(f'out/shot{"" if shell else "_ns"}_{k}.png', d.render(yaw=yaw,pitch=pitch,dist=0.8))

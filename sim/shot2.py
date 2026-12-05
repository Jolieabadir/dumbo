import imageio
from dumbo_sim import *
from PIL import Image
ims=[]
for cast in ('up','down','none'):
    d=Dumbo(shell=False, casters=cast)
    for _ in range(400): d.step(record=False)
    ims.append(d.render(800,600,45,-20,0.62)); ims.append(d.render(800,600,0,-89,0.7)); print(cast, d.mass, d.com().round(4)); d.close()
W=Image.new('RGB',(2400,1200))
for i,im in enumerate(ims): W.paste(Image.fromarray(im),((i//2)*800,(i%2)*600))
W.resize((1800,900)).save('out/_cast.png')

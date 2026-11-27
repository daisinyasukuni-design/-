import numpy as np, matplotlib; matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.collections import PolyCollection
d = np.fromfile('planter_D200.stl', dtype=[('n','<f4',3),('v','<f4',(3,3)),('a','<u2')], offset=84)
tri = d['v'].astype(float); n = d['n'].astype(float)
# 斜め上からの正投影
el, az = np.radians(18), np.radians(-60)
Rz = np.array([[np.cos(az),-np.sin(az),0],[np.sin(az),np.cos(az),0],[0,0,1]])
Rx = np.array([[1,0,0],[0,np.cos(el),-np.sin(el)],[0,np.sin(el),np.cos(el)]])
M = Rx@np.array([[1,0,0],[0,0,1],[0,-1,0]])@Rz
t = tri@M.T; nn = n@M.T
vis = nn[:,2] > 0
t, nn = t[vis], nn[:,][vis]
order = np.argsort(t[:,:,2].mean(1))
t, nn = t[order], nn[order]
L = np.array([-0.4,0.6,0.7]); L/=np.linalg.norm(L)
sh = np.clip(nn@L,0,1)*0.75+0.2
fig, ax = plt.subplots(figsize=(8,8), dpi=150)
pc = PolyCollection(t[:,:,:2], facecolors=np.stack([sh*0.93,sh*0.92,sh*0.88],1), edgecolors='none')
ax.add_collection(pc); ax.autoscale(); ax.set_aspect('equal'); ax.axis('off')
plt.savefig('preview.png', bbox_inches='tight', facecolor='white')

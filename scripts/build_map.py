import xml.etree.ElementTree as ET
import numpy as np
from scipy.ndimage import distance_transform_edt,label
from PIL import Image
import yaml,csv,math
from pathlib import Path
import argparse
parser = argparse.ArgumentParser(description='Generate the map into a separate output directory')
parser.add_argument('--output', type=Path, default=Path('generated_map'))
args = parser.parse_args()
P = args.output.resolve()
P.mkdir(parents=True, exist_ok=True)
WORLD = Path(__file__).resolve().parents[1] / 'worlds' / 'sparse_indoor_rooms.world'
res=.05; xmin=-7.; ymin=-9.; xmax=9.; ymax=7.
x=xmin+(np.arange(round((xmax-xmin)/res))+.5)*res
y=ymin+(np.arange(round((ymax-ymin)/res))+.5)*res
X,Y=np.meshgrid(x,y); occ=np.zeros(X.shape,bool)
def pose(e): return np.array([float(v) for v in e.findtext('pose','0 0 0 0 0 0').split()])
def combine(a,b):
 c,s=np.cos(a[5]),np.sin(a[5]); return np.array([a[0]+c*b[0]-s*b[1],a[1]+s*b[0]+c*b[1],a[2]+b[2],0,0,a[5]+b[5]])
for m in ET.parse(WORLD).findall('.//world/model'):
 for l in m.findall('link'):
  for col in l.findall('collision'):
   g=col.find('geometry'); p=combine(combine(pose(m),pose(l)),pose(col)); c,s=np.cos(p[5]),np.sin(p[5]); u=c*(X-p[0])+s*(Y-p[1]); v=-s*(X-p[0])+c*(Y-p[1]); box=g.find('box'); cyl=g.find('cylinder'); sph=g.find('sphere')
   if box is not None:
    a,b,h=map(float,box.findtext('size').split()); mask=(abs(u)<=a/2+res/2)&(abs(v)<=b/2+res/2)
   elif cyl is not None or sph is not None:
    q=cyl if cyl is not None else sph; r=float(q.findtext('radius')); h=float(q.findtext('length')) if cyl is not None else 2*r; mask=u*u+v*v<=(r+res/2)**2
   elif g.find('plane') is not None: continue
   else: raise ValueError(ET.tostring(g))
   if p[2]-h/2<1.5 and p[2]+h/2>.03: occ|=mask
# Keep outside of the intended building envelope unavailable; the world has open exterior edges.
occ|=(X<-5.65)|(X>7.65)|(Y<-7.85)|(Y>5.25)
clear=distance_transform_edt(~occ)*res
labels,n=label(clear>=.46)
def idx(a,b): return int((b-ymin)/res),int((a-xmin)/res)
for p in [(-3,0),(0,-.7),(0,3),(-3,3),(4,0),(6,2),(0,0),(0,-3),(6,-3)]: print(p,clear[idx(*p)],labels[idx(*p)])
print('components',[(i,int((labels==i).sum())) for i in range(1,n+1)])
Image.fromarray(np.flipud(np.where(occ,0,254).astype('uint8'))).save(P/'indoor_map.pgm')
(P/'indoor_map.yaml').write_text(yaml.safe_dump(dict(image='indoor_map.pgm',resolution=res,origin=[xmin,ymin,0.],negate=0,occupied_thresh=.65,free_thresh=.196,mode='trinary'),sort_keys=False))
import matplotlib.pyplot as plt
plt.figure(figsize=(9,9)); plt.imshow(np.flipud(labels),extent=[xmin,xmax,ymin,ymax],interpolation='nearest'); plt.xticks(range(-7,10));plt.yticks(range(-9,8));plt.grid();plt.savefig(P/'components.png')
# Preserve original destinations when they pass conservative clearance and connectivity.
points=[(0,3),(-3,3),(4,0),(6,2),(0,0),(0,-3),(6,-3)]
assert all(labels[idx(*p)]==labels[idx(-3,0)] and clear[idx(*p)]>=.46 for p in points)
with (P/'valid_waypoints.csv').open('w') as f:
 w=csv.writer(f);w.writerow(['x','y']);w.writerows(points)
plt.close('all');fig,ax=plt.subplots(figsize=(8,8));ax.imshow(np.flipud(np.where(occ,0,254)),cmap='gray',vmin=0,vmax=255,extent=[xmin,xmax,ymin,ymax]);ax.contour(X,Y,clear,levels=[.46],colors=['#a0a0a0'],linewidths=.5)
for i,(a,b) in enumerate(points,1): ax.plot(a,b,'bo');ax.text(a+.12,b+.12,str(i),color='blue')
for i,(a,b) in enumerate([(-3,0),(0,-.7)],1): ax.plot(a,b,'g^');ax.text(a+.12,b+.12,'T'+str(i),color='green')
ax.set(xlabel='World X (m)',ylabel='World Y (m)',title='Prebuilt collision map and validated waypoint centers');ax.set_aspect('equal');fig.savefig(P/'map_preview.png',dpi=150,bbox_inches='tight')

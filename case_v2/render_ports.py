import numpy as np, manifold3d as m3, trimesh, matplotlib; matplotlib.use('Agg'); import matplotlib.pyplot as plt
from matplotlib.patches import PathPatch
from matplotlib.path import Path
plt.rcParams['font.family']='Noto Sans CJK JP'
t=trimesh.load('box_v2.stl'); M=m3.Manifold(m3.Mesh(t.vertices.astype(np.float32), t.faces.astype(np.uint32)))
OX,OY=t.bounds[1][0],t.bounds[1][1]
def wall(M, mat, at):
    cs=M.transform(mat).slice(at); return cs.to_polygons()
fig,ax=plt.subplots(1,2,figsize=(13,4.4),gridspec_kw={'width_ratios':[77,34]})
# y=OY-0.4 の断面: (x,y,z)->(x,z,y)
P=wall(M, np.array([[1,0,0,0],[0,0,1,0],[0,1,0,0]],float), OY-0.4)
ax[0].add_patch(PathPatch(Path.make_compound_path(*[Path(np.vstack([p,p[:1]]),closed=True) for p in P]), fc='0.6', ec='k', lw=.5))
ax[0].set_xlim(-1,OX+1); ax[0].set_ylim(-1,40); ax[0].set_aspect('equal'); ax[0].grid(alpha=.3)
ax[0].set_title('+y の長辺（x 軸どおり：左 = カメラケーブル側／右 = microSD 側）')
for x,l in ((21.6,'USB-C'),(31.6,'電源\nボタン'),(63.5,'LED')): ax[0].text(x,4,l,ha='center',color='red',fontsize=9)
P=wall(M, np.array([[0,1,0,0],[0,0,1,0],[1,0,0,0]],float), OX-0.8)
ax[1].add_patch(PathPatch(Path.make_compound_path(*[Path(np.vstack([p,p[:1]]),closed=True) for p in P]), fc='0.6', ec='k', lw=.5))
ax[1].set_xlim(-1,OY+1); ax[1].set_ylim(-1,40); ax[1].set_aspect('equal'); ax[1].grid(alpha=.3); ax[1].set_title('+x 端（microSD）')
plt.tight_layout(); plt.savefig('v2_ports.png',dpi=90)

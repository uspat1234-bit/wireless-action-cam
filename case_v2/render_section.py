import numpy as np, manifold3d as m3, trimesh, pickle, matplotlib; matplotlib.use('Agg'); import matplotlib.pyplot as plt
from matplotlib.patches import PathPatch; from matplotlib.path import Path
plt.rcParams['font.family']='Noto Sans CJK JP'
def M(t): return m3.Manifold(m3.Mesh(np.asarray(t.vertices,np.float32), np.asarray(t.faces,np.uint32)))
def draw(ax, man, mat, at, fc, lab=None):
    P=man.transform(mat).slice(at).to_polygons()
    if P: ax.add_patch(PathPatch(Path.make_compound_path(*[Path(np.vstack([p,p[:1]]),closed=True) for p in P]), fc=fc, ec='k', lw=.4, label=lab))
B=trimesh.load('box_v2.stl'); L=trimesh.load('lid_v2.stl'); F=trimesh.load('foot_v2.stl'); parts=pickle.load(open('parts.pkl','rb'))
OX,OY=B.bounds[1][0],B.bounds[1][1]
XZ=np.array([[1,0,0,0],[0,0,1,0],[0,1,0,0]],float); YZ=np.array([[0,1,0,0],[0,0,1,0],[1,0,0,0]],float)
cols=plt.cm.tab10.colors
fig,ax=plt.subplots(1,2,figsize=(15,5.5),gridspec_kw={'width_ratios':[80,40]})
for a,mat,at,xl in ((ax[0],XZ,OY/2,OX),(ax[1],YZ,20.0,OY)):
    for m,c in ((B,'0.75'),(L,'0.6'),(F,'tab:orange')): draw(a,M(m),mat,at,c)
    for i,(k,t) in enumerate(parts.items()): draw(a,M(t),mat,at,cols[i%10],k if a is ax[0] else None)
    a.set_xlim(-2,xl+2); a.set_ylim(-23,44); a.set_aspect('equal'); a.grid(alpha=.3)
ax[0].set_title('長手方向の断面（左 = カメラケーブルの折り返し／右 = microSD）'); ax[1].set_title('短手方向の断面（x=20）')
ax[0].legend(fontsize=7,loc='lower right'); plt.tight_layout(); plt.savefig('v2_section.png',dpi=85)

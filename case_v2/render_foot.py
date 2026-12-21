import numpy as np, manifold3d as m3, trimesh, matplotlib; matplotlib.use('Agg'); import matplotlib.pyplot as plt
from matplotlib.patches import PathPatch; from matplotlib.path import Path
plt.rcParams['font.family']='Noto Sans CJK JP'
def M(f):
    t=trimesh.load(f); return m3.Manifold(m3.Mesh(t.vertices.astype(np.float32), t.faces.astype(np.uint32))), t
def draw(ax, man, mat, at, fc):
    P=man.transform(mat).slice(at).to_polygons()
    if P: ax.add_patch(PathPatch(Path.make_compound_path(*[Path(np.vstack([p,p[:1]]),closed=True) for p in P]), fc=fc, ec='k', lw=.5))
B,bt=M('box_v2.stl'); F,_=M('foot_v2.stl'); FP,fpt=M('foot_v2_print.stl')
OY=bt.bounds[1][1]; XZ=np.array([[1,0,0,0],[0,0,1,0],[0,1,0,0]],float)
fig,ax=plt.subplots(1,3,figsize=(16,4.6),gridspec_kw={'width_ratios':[80,80,40]})
for a,y,t in ((ax[0],OY/2,'断面：ネジの位置（y=中心）'),(ax[1],OY/2+3.15,'断面：爪の位置')):
    draw(a,B,XZ,y,'0.75'); draw(a,F,XZ,y,'tab:orange')
    a.set_xlim(-2,80); a.set_ylim(-22,12); a.set_aspect('equal'); a.grid(alpha=.3); a.set_title(t)
ax[0].text(39,5,'箱（底だけ表示）',ha='center'); ax[0].text(14.6,-9,'M3皿ネジ\n＋ナット',ha='center',fontsize=8)
# 印刷向き：真横から（x-z 面）
draw(ax[2],FP,XZ,fpt.bounds[1][1]/2+3.15,'tab:orange')
ax[2].set_xlim(-2,fpt.bounds[1][0]+2); ax[2].set_ylim(-1,fpt.bounds[1][2]+2); ax[2].set_aspect('equal'); ax[2].grid(alpha=.3)
ax[2].axhline(0,color='k',lw=2); ax[2].set_title('足の印刷向き（下がベッド）')
plt.tight_layout(); plt.savefig('v2_foot.png',dpi=85)

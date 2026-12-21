"""
Wireless Action Cam ケース v2（パラメトリック）
- Pi Zero 2 W + PiSugar 3 はフタに M2.5 ネジ4本で吊り下げ（PiSugar のスタッドに共締め）
- 箱とフタは長辺の壁から M2 ネジ4本で固定
- Camera Module 3 Wide はフタ裏のカラー（位置決め）＋M2 ネジ4本
- 背面中央に GoPro 互換の足（なだらか形状、ヒンジ軸は短辺方向＝縦持ちでチルト）
座標：組み立て状態、x=長辺、y=短辺、z=上（z=0 が箱の床の外面、足は z<0）
"""
import numpy as np, manifold3d as m3, trimesh
S = 64
# ---------- 寸法パラメータ（実測に合わせてここを直す） ----------
W, FL, LT = 1.6, 2.0, 2.0        # 壁厚 / 床厚 / フタ厚
CLR, CAB = 0.5, 8.0              # 基板まわりの隙間 / CSIケーブルの U 字折り返し用の余裕
PORT_Y = 0.5                     # Pi の mini HDMI / micro USB の出っ張りぶん、長辺側に追加する隙間（両側）
MIRROR_X = True                  # True: microSD を +x 端、カメラケーブルの折り返しを -x 端にする
PI_L, PI_W, HOLE = 65.0, 30.0, 3.5
BAT, SUG, STUD, PIT = 12.0, 1.5, 3.5, 1.4   # 電池厚 / PiSugar基板 / Pi-PiSugar間スタッド / Pi基板
GAP_FLOOR, POST_GAP = 1.0, 1.0   # 電池と床の隙間 / 支柱と PiSugar の隙間（スポンジテープで埋める）
CAM_LENS, RECESS, CAM_PCB, IMU_GAP = 11.3, 0.5, 1.0, 5.0
LENS_D, COLLAR_IN = 7.4, 9.2     # レンズ穴 / AFハウジングの位置決めカラー内寸
IMU_L, IMU_W, IMU_T = 12.8, 10.2, 2.6   # ICM-42688-P モジュール
IMU_X = 22.0                     # IMU ポケットの中心（x）。カメラと同じフタに固定するので一体で動く
CABLE_W = 16.0                   # カメラケーブルの幅（15ピン側）
# PiSugar 3 の側面の開口（元の PiSugar 3 用ケースから採寸。x は PiSugar 基板の端からの距離、+y 側の長辺）
PS_OPEN = {'USB-C': (47.6, 57.3, 5.5), '電源ボタン': (40.1, 42.8, 4.0), 'LED': (7.8, 11.3, 4.0)}  # (x0, x1, 高さ)  電源ボタンは実物合わせで 1mm 小さく
PS_FLIP = False                  # True: USB-C をカメラケーブル側ではなく microSD 側（-x）に寄せる
PS_SIDE = +1                     # +1: +y の長辺 / -1: -y の長辺
PS_SHIFT = 2.0                   # PiSugar の3つの穴を microSD と反対側へずらす量（実物合わせ）
PS_EXTRA = {'USB-C': -1.0}       # 穴ごとの追加ずらし（負 = microSD 側）
PS_DZ = {'USB-C': 0.5, '電源ボタン': 1.0, 'LED': 1.0}   # 穴ごとの高さ調整（正 = フタ側、実物合わせ）
SD_DZ = 1.0                      # microSD 開口の高さ調整（正 = フタ側）
OPEN_MARGIN = 0.7                # 採寸誤差ぶん開口を広げる（片側）
# ------------------------------------------------------------------
IX, IY = PI_L + 2*CLR + CAB, PI_W + 2*CLR + 2*PORT_Y
OX, OY, R = IX + 2*W, IY + 2*W, 3.0
PX0, PY0 = W + CLR, W + CLR + PORT_Y
HX = [PX0 + HOLE, PX0 + PI_L - HOLE]; HY = [PY0 + HOLE, PY0 + PI_W - HOLE]
zf = FL; z_batb = zf + GAP_FLOOR; z_sb = z_batb + BAT; z_st = z_sb + SUG
z_pb = z_st + STUD; z_pt = z_pb + PIT
CAM_BOSS = CAM_LENS - (LT - RECESS)
z_li = z_pt + IMU_GAP + CAM_PCB + CAM_BOSS; z_rim = z_li; z_top = z_li + LT
BOSS_TRIM = 2.0                  # カメラ支柱と位置決め枠を短くする量（カメラがフタに近づき、レンズがフタ面から少し出る）
CB = CAM_BOSS - BOSS_TRIM        # 実際の支柱の長さ
# カメラ：コネクタ側を +x（Pi の CSI コネクタ側）へ向ける
LX, LY = 45.0, OY/2
CAM_SHIFT = -5.0                                     # 支柱（＝カメラ基板）をレンズに対してずらす量。負 = IMU 側（実物合わせ）
cam_cx = LX + 14.4 + CAM_SHIFT                       # コネクタ側の基板端
CAM_HX = [cam_cx - 21.862, cam_cx - 9.362]; CAM_HY = [LY - 10.5, LY + 10.5]
SIDE_X = [20.0, 57.0]; z_side = z_rim - 2.5          # 箱-フタ固定ネジ

def cyl(r, h, r2=None, x=0, y=0, z=0): return m3.Manifold.cylinder(h, r, r if r2 is None else r2, S).translate((x, y, z))
def box(x0, x1, y0, y1, z0, z1): return m3.Manifold.cube((x1-x0, y1-y0, z1-z0)).translate((x0, y0, z0))
def rbox(x0, x1, y0, y1, z0, z1, r):
    return m3.Manifold.batch_hull([cyl(r, z1-z0, x=x, y=y, z=z0) for x in (x0+r, x1-r) for y in (y0+r, y1-r)])
def ycyl(r, x, z, y0, y1):
    return m3.Manifold.cylinder(y1-y0, r, r, S).transform(np.array([[1,0,0,0],[0,0,1,0],[0,-1,0,0]], float)).translate((x, y0, z))
def tm(m):
    me = m.to_mesh(); return trimesh.Trimesh(me.vert_properties[:, :3], me.tri_verts)

# ---------- 箱 ----------
boxm = rbox(0, OX, 0, OY, 0, z_rim, R) - rbox(W, OX-W, W, OY-W, zf, z_rim+1, R-W)
for sx in SIDE_X:                   # フタ固定ネジの通し穴
    boxm -= ycyl(1.2, sx, z_side, -1, W+0.5); boxm -= ycyl(1.2, sx, z_side, OY-W-0.5, OY+1)
for i in range(4):                  # 放熱スリット（長辺の壁、Pi の高さ。電源ボタンの凹みを避ける）
    x = 22 + i*4.0
    for y0, y1 in ((-1, W+0.5), (OY-W-0.5, OY+1)):
        boxm -= box(x-0.8, x+0.8, y0, y1, z_pb-1, z_pt+6)
SD_W, SD_C = 14.0, PY0 + PI_W - 16.9   # microSD 開口の幅 / 中心（+x 端を外から見て中央から約 1.8mm 左。実物合わせ）
boxm -= box(-1, W+0.5, SD_C-SD_W/2, SD_C+SD_W/2, z_pb-1.5+SD_DZ, z_pt+2.0+SD_DZ)   # -x端：microSD の抜き差し用
z_sc = (z_sb + z_st) / 2            # PiSugar 基板の厚み中心（USB-C・ボタンは基板の縁にまたがって付いている）
for name, (a0, a1, hgt) in PS_OPEN.items():
    if PS_FLIP: a0, a1 = PI_L - a1, PI_L - a0
    sh = PS_SHIFT + PS_EXTRA.get(name, 0.0); dz = PS_DZ.get(name, 0.0)
    x0, x1 = PX0 + a0 + sh - OPEN_MARGIN, PX0 + a1 + sh + OPEN_MARGIN
    w0, w1 = ((OY-W-0.5, OY+1) if PS_SIDE > 0 else (-1, W+0.5))
    r = min(1.2, hgt/2 - 0.01)
    op = m3.Manifold.batch_hull([ycyl(r, x, z, w0, w1) for x in (x0+r, x1-r) for z in (z_sc+dz-hgt/2+r, z_sc+dz+hgt/2-r)])
    boxm -= op
    if name == '電源ボタン':        # 外側を浅く凹ませて、ぶつけても押されにくく＆指先の位置が分かるように
        cx, cz = (x0+x1)/2, z_sc + dz
        yo = OY if PS_SIDE > 0 else 0
        boxm -= m3.Manifold.cylinder(0.8, 3.3, 2.6, S).transform(np.array([[1,0,0,0],[0,0,PS_SIDE,0],[0,-1,0,0]], float) if PS_SIDE<0 else np.array([[1,0,0,0],[0,0,-1,0],[0,1,0,0]], float)).translate((cx, yo + 0.01*PS_SIDE, cz))
# ---------- GoPro 互換の足（別パーツ、M3 皿ネジ2本で箱の底に固定） ----------
# 箱の内側から皿ネジ（床に沈めて面一）→ 足のプレートの六角穴にナット
ft, gap, fr, fh, sd, fb = 3.0, 3.3, 7.5, 10.0, 5.3, 20.0   # 爪厚 / 爪間 / 先端半径 / 穴中心の高さ / M5穴 / 付け根の広がり
FP_T, FP_W, FP_L = 3.5, 16.0, 56.0     # 足のプレート：厚 / 幅(y) / 長さ(x)
FS_X = 24.0                            # 固定ネジ位置（中心から ±x）
NUT_AF, NUT_D = 5.8, 2.6               # M3 ナット穴（二面幅 / 深さ）
for sx in (-FS_X, FS_X):               # 箱の床：M3 通し＋皿ザグリ（内側）
    boxm -= cyl(1.7, FL + 2, x=OX/2+sx, y=OY/2, z=-1)
    boxm -= cyl(1.7, 1.75, 3.3, x=OX/2+sx, y=OY/2, z=FL-1.7)
    boxm -= cyl(3.3, 1.0, x=OX/2+sx, y=OY/2, z=FL-0.01)
# 足（組み立て座標：プレート上面 = 箱の床の外面 z=0、爪は下向き）
foot = rbox(OX/2-FP_L/2, OX/2+FP_L/2, OY/2-FP_W/2, OY/2+FP_W/2, -FP_T, 0, 3.0)
arc = [(fr*np.cos(a), -fh + fr*np.sin(a)) for a in np.linspace(0, 2*np.pi, S, endpoint=False)]
prof = m3.CrossSection.hull_points(arc + [(-fb, 0.3), (fb, 0.3)])
# M5 穴はティアドロップ（横倒し印刷で穴の上側＝+x が垂れないように）
hole = m3.CrossSection.hull_points([(sd/2*np.cos(a), -fh + sd/2*np.sin(a)) for a in np.linspace(0, 2*np.pi, S, endpoint=False)] + [(sd/2*1.41, -fh)])
prof = prof - hole
fin = m3.Manifold.extrude(prof, ft).transform(np.array([[1,0,0,0],[0,0,1,0],[0,1,0,0]], float))   # (u,v,w)->(x=u, y=w, z=v)
for i in range(2):
    foot += fin.translate((OX/2, OY/2 - (gap/2 + ft) + i*(ft + gap), -FP_T))
for sx in (-FS_X, FS_X):
    foot -= cyl(1.7, FP_T + 2, x=OX/2+sx, y=OY/2, z=-FP_T-1)
    foot -= m3.Manifold.cylinder(NUT_D + 0.01, NUT_AF/np.sqrt(3), NUT_AF/np.sqrt(3), 6).translate((OX/2+sx, OY/2, -FP_T-0.01))

# ---------- フタ ----------
SK, SKT, SKC = 5.0, 1.4, 0.2        # 差し込み縁の深さ / 厚さ / すき間
lid = rbox(0, OX, 0, OY, z_li, z_top, R)
lid += rbox(W+SKC, OX-W-SKC, W+SKC, OY-W-SKC, z_li-SK, z_li+0.01, R-W-SKC) - rbox(W+SKC+SKT, OX-W-SKC-SKT, W+SKC+SKT, OY-W-SKC-SKT, z_li-SK-1, z_li+1, 1.0)
for sx in SIDE_X:                   # 固定ネジ用の座
    lid += box(sx-3, sx+3, W+SKC, W+SKC+SKT+2.0, z_li-SK, z_li+0.01)
    lid += box(sx-3, sx+3, OY-W-SKC-SKT-2.0, OY-W-SKC, z_li-SK, z_li+0.01)
for hx in HX:                       # Pi 固定ボス（先端は Pi のパッドに当たる細径）
    for hy in HY:
        lid += cyl(3.0, z_li - (z_pt+1.5) + 0.01, x=hx, y=hy, z=z_pt+1.5) + cyl(2.75, 1.5, x=hx, y=hy, z=z_pt)
for hx in CAM_HX:                   # カメラ用ボス
    for hy in CAM_HY:
        lid += cyl(2.4, CB + 0.01, x=hx, y=hy, z=z_li - CB)
lid += box(LX-COLLAR_IN/2-1.2, LX+COLLAR_IN/2+1.2, LY-COLLAR_IN/2-1.2, LY+COLLAR_IN/2+1.2, z_li-(4.0-BOSS_TRIM), z_li+0.01) \
     - box(LX-COLLAR_IN/2, LX+COLLAR_IN/2, LY-COLLAR_IN/2, LY+COLLAR_IN/2, z_li-5, z_li+max(0.02, 7.2-CB+0.3))   # AF ハウジングがフタに少し入り込むぶんの逃げ
# IMU ポケット（フタ裏に押し込み＋接着。+y 側に配線の切り欠き）
PI_, PW_ = IMU_L + 0.4, IMU_W + 0.4
lid += box(IMU_X-PI_/2-1.2, IMU_X+PI_/2+1.2, OY/2-PW_/2-1.2, OY/2+PW_/2+1.2, z_li-IMU_T, z_li+0.01) \
     - box(IMU_X-PI_/2, IMU_X+PI_/2, OY/2-PW_/2, OY/2+PW_/2, z_li-IMU_T-1, z_li+0.02) \
     - box(IMU_X-4, IMU_X+4, OY/2+PW_/2-0.5, OY/2+PW_/2+2, z_li-IMU_T-1, z_li+0.02)
# 穴あけ
for hx in HX:
    for hy in HY:
        lid -= cyl(1.4, z_top - z_pt + 2, x=hx, y=hy, z=z_pt-1)          # M2.5 通し
        lid -= cyl(2.35, z_top - (z_pt+3.0) + 1, x=hx, y=hy, z=z_pt+3.0)  # 座ぐり（先端に 3mm 残す）
for hx in CAM_HX:
    for hy in CAM_HY:
        lid -= cyl(0.8, CB + 1, x=hx, y=hy, z=z_li - CB - 0.5)  # M2 タッピング下穴
lens_top = z_top - RECESS
lid -= cyl(LENS_D/2, lens_top - z_li + 2, x=LX, y=LY, z=z_li-1)
lid -= cyl(LENS_D/2, RECESS + 0.02, LENS_D/2 + RECESS*1.9 + 0.3, x=LX, y=LY, z=lens_top)   # 120°用の面取り
for sx in SIDE_X:
    lid -= ycyl(0.8, sx, z_side, W-0.5, W+SKC+SKT+2.5); lid -= ycyl(0.8, sx, z_side, OY-W-SKC-SKT-2.5, OY-W+0.5)

def mx(m): return m.mirror((1, 0, 0)).translate((OX, 0, 0)) if MIRROR_X else m
boxm, lid = mx(boxm), mx(lid)
B, L, F = tm(boxm), tm(lid), tm(foot)
B.export('box_v2.stl'); L.export('lid_v2.stl'); F.export('foot_v2.stl')
# 印刷向き
bp = B.copy(); bp.apply_translation(-bp.bounds[0]); bp.export('box_v2_print.stl')            # 底を下（サポート不要）
fp = F.copy(); fp.apply_transform(trimesh.transformations.rotation_matrix(-np.pi/2, [0,1,0])); fp.apply_translation(-fp.bounds[0]); fp.export('foot_v2_print.stl')   # 横倒し：積層が爪の伸びる向きに沿う
lp = L.copy(); lp.apply_transform(trimesh.transformations.rotation_matrix(np.pi, [1,0,0])); lp.apply_translation(-lp.bounds[0]); lp.export('lid_v2_print.stl')

# ---------- 部品のダミー（干渉チェック用） ----------
parts = {
 'Pi基板':      box(PX0, PX0+PI_L, PY0, PY0+PI_W, z_pb, z_pt),
 'Pi上面部品':  box(PX0+5, PX0+PI_L-5, PY0+1, PY0+PI_W-1, z_pt, z_pt+3.0),
 'PiSugar基板': box(PX0, PX0+PI_L, PY0, PY0+PI_W, z_sb, z_st),
 '電池':        box(PX0+6.5, PX0+58.5, PY0+1.5, PY0+28.5, z_batb, z_sb),
 'カメラ基板':  box(cam_cx-23.862, cam_cx, LY-12.5, LY+12.5, z_li-CB-CAM_PCB, z_li-CB),
 'AFハウジング':box(LX-4.3, LX+4.3, LY-4.3, LY+4.3, z_li-CB, z_li-CB+7.2),
 'レンズ':      cyl(6.95/2, CAM_LENS-7.2, x=LX, y=LY, z=z_li-CB+7.2),
 'IMU':         box(IMU_X-IMU_L/2, IMU_X+IMU_L/2, OY/2-IMU_W/2, OY/2+IMU_W/2, z_li-IMU_T, z_li-0.05),
}
# Pi の穴まわり（ボスが当たる所）は部品なしとして、上面部品のダミーから除く
for hx in HX:
    for hy in HY:
        parts['Pi上面部品'] -= cyl(3.5, 4, x=hx, y=hy, z=z_pt-0.5)
# カメラ基板の穴まわりも同様
for hx in CAM_HX:
    for hy in CAM_HY:
        parts['カメラ基板'] -= cyl(2.5, 3, x=hx, y=hy, z=z_li-CB-CAM_PCB-1)

# カメラケーブル：Pi の CSI コネクタ（+x 端、Pi 上面）→ +x へ出て U 字に折り返し → カメラのコネクタ（+x 端、基板表面側）
def ribbon(pts, w=CABLE_W, t=0.4):
    m = None
    for (x0, z0), (x1, z1) in zip(pts, pts[1:]):
        seg = m3.Manifold.batch_hull([box(x-0.01, x+0.01, LY-w/2, LY+w/2, z-t/2, z+t/2) for x, z in ((x0, z0), (x1, z1))])
        m = seg if m is None else m + seg
    return m
z_pc = z_pt + 0.8; z_cc = z_li - CB + 0.8; xe = PX0 + PI_L
bend = [(xe-3, z_pc), (xe+1.5, z_pc)] + [(xe+1.5 + (z_cc-z_pc)/2*np.sin(a), (z_pc+z_cc)/2 - (z_cc-z_pc)/2*np.cos(a)) for a in np.linspace(0.3, np.pi-0.3, 8)] + [(xe+1.5, z_cc), (cam_cx-2, z_cc)]
parts['カメラケーブル'] = ribbon(bend)
parts = {k: mx(v) for k, v in parts.items()}
print(f'外形 {OX:.1f} x {OY:.1f} x {z_top:.1f} mm（足を除く）／ 足込み {z_top+FP_T+fh+fr:.1f} mm')
print(f'Pi上面 z={z_pt:.1f}  フタ内面 z={z_li:.1f}  カメラ基板表 z={z_li-CB:.1f}')
bad = False
for name, p in parts.items():
    for cname, c in (('箱', boxm), ('フタ', lid)):
        v = (p ^ c).volume()
        if v > 0.05: print(f'干渉: {name} × {cname} = {v:.2f} mm3'); bad = True
names = list(parts)
for i in range(len(names)):
    for j in range(i+1, len(names)):
        v = (parts[names[i]] ^ parts[names[j]]).volume()
        if v > 0.05 and {names[i], names[j]} != {'Pi基板', 'Pi上面部品'}: print(f'部品どうし: {names[i]} × {names[j]} = {v:.2f} mm3')
print(f'ケーブル U 字の外側〜箱の内壁: {OX-W-(xe+1.5+(z_cc-z_pc)/2):.1f} mm／ケーブルとフタのPiボスの隙間(片側): {(HY[1]-3.0-(LY+CABLE_W/2)):.2f} mm')
print('部品とケースの干渉なし' if not bad else '')
print('箱×フタ 干渉', round((boxm ^ lid).volume(), 3), 'mm3／箱×足 干渉', round((boxm ^ foot).volume(), 3), 'mm3')
for n, t in (('箱', B), ('フタ', L), ('足', F)):
    print(f'{n}: watertight={t.is_watertight}  {t.volume/1000*1.24:.1f} g（PLA 充填100%）')
import pickle; pickle.dump({k: tm(v) for k, v in parts.items()}, open('parts.pkl', 'wb'))

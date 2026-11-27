"""
石目調リブ植木鉢 STL 生成スクリプト
口の外径 200 mm / 高さ 170 mm / 底径 140 mm / 肉厚 3 mm / 底厚 4 mm / 排水穴 φ16
使い方:  python3 make_planter.py   ->  planter_D200.stl
"""
import numpy as np

# ---------------- 寸法パラメータ (mm) ----------------
D_TOP   = 200.0   # 口の外径
D_BOT   = 140.0   # 底の外径
D_MAX   = 204.0   # 胴の最大径（口よりわずかに膨らませて口をすぼめる）
H       = 170.0   # 高さ
WALL    = 3.0     # 側壁の肉厚
FLOOR   = 4.0     # 底の厚さ
HOLE_D  = 16.0    # 排水穴径
PITCH   = 3.5     # 横リブのピッチ
RIB_AMP = 0.9     # リブの高さ（外側への盛り上がり最大値）
RIM_BAND = 6.0    # 口元の平滑帯（模様なし）
FOOT_BAND = 3.0   # 底際の平滑帯
N_THETA = 480     # 周方向分割
DZ      = 0.5     # 高さ方向分割

rb, rt, rm = D_BOT/2, D_TOP/2, D_MAX/2
# r(z) = rb + K*sin(c*pi*t) で、最大径 rm・口径 rt を満たす c, K を求める
K = rm - rb
c = (np.pi - np.arcsin((rt - rb) / K)) / np.pi

def r_out(z):
    return rb + K*np.sin(c*np.pi*z/H)

# ---------------- 模様（変位）関数 ----------------
rng = np.random.default_rng(7)
def value_noise(u, v, nu, nv, seed):
    """周期的なバリューノイズ（u: 0-1 周方向, v: 任意）"""
    g = np.random.default_rng(seed).random((nv+2, nu))
    x = u*nu; y = v
    i0 = np.floor(x).astype(int) % nu; i1 = (i0+1) % nu; fx = x-np.floor(x)
    j0 = np.clip(np.floor(y).astype(int), 0, nv); j1 = j0+1; fy = y-np.floor(y)
    sx = fx*fx*(3-2*fx); sy = fy*fy*(3-2*fy)
    a = g[j0,i0]*(1-sx)+g[j0,i1]*sx
    b = g[j1,i0]*(1-sx)+g[j1,i1]*sx
    return a*(1-sy)+b*sy

def displacement(theta, z):
    u = theta/(2*np.pi)
    # リブの線をわずかに波打たせる
    wav = 0.6*(value_noise(u, z/25.0, 40, int(H/25)+2, 1)-0.5)
    phase = (z + wav)/PITCH
    rib = 0.5*(1+np.cos(2*np.pi*phase))          # 0..1 の横リブ
    rib = rib**1.5                                 # 山を細く、谷を広く
    # リブを短い粒状にちぎる（写真の石目・ツブツブ感）
    row = np.floor(phase)
    grain = value_noise(u, row*0.37 + 0.0, 260, int(H/PITCH*0.37)+3, 2)
    grain = np.clip((grain-0.25)/0.5, 0, 1)
    fine = value_noise(u, z/1.5, 400, int(H/1.5)+2, 3)
    d = RIB_AMP*rib*(0.35+0.65*grain) + 0.15*(fine-0.5)
    # 口元・底際は滑らかに
    fade = np.clip((H-RIM_BAND-z)/2.0, 0, 1)*np.clip((z-FOOT_BAND)/2.0, 0, 1)
    return np.maximum(d, 0)*fade

# ---------------- 断面プロファイル（閉じた多角形） ----------------
z_out = np.arange(0, H+1e-9, DZ); z_out[-1] = H
z_in  = z_out[(z_out > FLOOR)][::-1]
z_in  = np.concatenate([[H], z_in[z_in < H], [FLOOR]])
hr = HOLE_D/2
prof = []   # (r, z, textured?)
prof.append((hr, 0.0, False))
for z in z_out:  prof.append((r_out(z), z, True))
for z in z_in:   prof.append((r_out(z)-WALL, z, False))
prof.append((hr, FLOOR, False))
prof = np.array(prof, dtype=float)

# ---------------- 回転して頂点生成 ----------------
th = np.linspace(0, 2*np.pi, N_THETA, endpoint=False)
P = len(prof)
R = np.repeat(prof[:,0][:,None], N_THETA, 1)
Z = np.repeat(prof[:,1][:,None], N_THETA, 1)
tex = prof[:,2].astype(bool)
TH = np.broadcast_to(th, (P, N_THETA))
R[tex] += displacement(TH[tex], Z[tex])
V = np.stack([R*np.cos(TH), R*np.sin(TH), Z], -1).reshape(-1, 3)

idx = np.arange(P*N_THETA).reshape(P, N_THETA)
a = idx; b = np.roll(idx, -1, 0); c_ = np.roll(idx, -1, 1); d_ = np.roll(b, -1, 1)
F = np.concatenate([np.stack([a, b, d_], -1).reshape(-1,3),
                    np.stack([a, d_, c_], -1).reshape(-1,3)])
# 向きの確認（符号付き体積が正になるように）
v0, v1, v2 = V[F[:,0]], V[F[:,1]], V[F[:,2]]
vol = np.einsum('ij,ij->i', v0, np.cross(v1, v2)).sum()/6
if vol < 0:
    F = F[:, ::-1]; v1, v2 = v2, v1; vol = -vol

# ---------------- バイナリSTL書き出し ----------------
n = np.cross(v1-v0, v2-v0); n /= np.linalg.norm(n, axis=1, keepdims=True)+1e-12
rec = np.zeros(len(F), dtype=[('n','<f4',3),('v','<f4',(3,3)),('a','<u2')])
rec['n'] = n; rec['v'] = np.stack([v0, v1, v2], 1)
with open('planter_D200.stl', 'wb') as f:
    f.write(b'Textured planter D200'.ljust(80, b' '))
    f.write(np.uint32(len(F)).tobytes()); f.write(rec.tobytes())
print(f'triangles={len(F)}  volume={vol/1000:.1f} cm3  '
      f'size={np.ptp(V[:,0]):.1f} x {np.ptp(V[:,1]):.1f} x {np.ptp(V[:,2]):.1f} mm')
print(f'rim outer D = {2*r_out(H):.1f} mm, max D = {2*R.max():.1f} mm')

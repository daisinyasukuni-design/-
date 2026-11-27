import numpy as np, matplotlib; matplotlib.use('Agg')
import matplotlib.pyplot as plt
plt.rcParams['font.family'] = 'WenQuanYi Zen Hei'
H=170; rb=70; rm=102; rt=100; W=3; FL=4; hr=8
K=rm-rb; c=(np.pi-np.arcsin((rt-rb)/K))/np.pi
z=np.linspace(0,H,300); ro=rb+K*np.sin(c*np.pi*z/H); zi=z[z>=FL]; ri=rb+K*np.sin(c*np.pi*zi/H)-W
fig,ax=plt.subplots(figsize=(11,8.5),dpi=150)
# 右半分：断面（ハッチング）
sec_r=np.concatenate([[hr],ro,ri[::-1],[hr]]); sec_z=np.concatenate([[0],z,zi[::-1],[FL]])
ax.fill(sec_r,sec_z,facecolor='none',edgecolor='k',hatch='////',lw=1.4)
# 左半分：外形（リブを細線で表現）
ax.plot(-ro,z,'k',lw=1.4); ax.plot([-rt,rt],[H,H],'k',lw=1.4); ax.plot([-rb,0],[0,0],'k',lw=1.4)
ax.plot(-(ri),zi,'k--',lw=0.6)
for zz in np.arange(5,H-6,3.5):
    r=rb+K*np.sin(c*np.pi*zz/H); ax.plot([-r,-0.0],[zz,zz],color='0.55',lw=0.4)
ax.plot([0,0],[-15,H+15],'k-.',lw=0.7)   # 中心線
def dim_h(x1,x2,y,t,off=4):
    ax.annotate('',(x1,y),(x2,y),arrowprops=dict(arrowstyle='<->',lw=0.8)); ax.text((x1+x2)/2,y+off,t,ha='center',fontsize=10)
def dim_v(x,y1,y2,t):
    ax.annotate('',(x,y1),(x,y2),arrowprops=dict(arrowstyle='<->',lw=0.8)); ax.text(x+3,(y1+y2)/2,t,va='center',fontsize=10,rotation=90)
dim_h(-rt,rt,H+12,'φ200（口の外径）')
dim_h(-rt+W,rt-W,H-14,'φ194（口の内径）')
dim_h(-rb,rb,-14,'φ140（底径）',off=-9)
zmax=H*0.5/c; dim_h(-rm,rm,zmax,'φ204（最大径）')
dim_v(rm+18,0,H,'170（高さ）')
dim_h(-hr,hr,-30,'φ16 排水穴',off=-9)
ax.annotate('肉厚 3',(rt-1.5,H-30),(rt+25,H-45),arrowprops=dict(arrowstyle='->',lw=0.7),fontsize=10)
ax.annotate('底厚 4',(40,2),(45,-35),arrowprops=dict(arrowstyle='->',lw=0.7),fontsize=10)
ax.text(-rt,-60,'外形線: r(z)=70+32·sin(0.613π·z/170)  [mm]\n'
        '模様: 横リブ ピッチ3.5 / 高さ0.9（外側へ盛り上げ）、口元6mm・底際3mm は平滑帯\n'
        '左半分：外観図（リブ線）　右半分：断面図　単位 mm', fontsize=9, va='top')
ax.set_title('石目調リブ植木鉢　口径φ200　半断面図',fontsize=14)
ax.set_aspect('equal'); ax.axis('off'); ax.set_xlim(-135,145); ax.set_ylim(-95,200)
plt.savefig('drawing.png',bbox_inches='tight',facecolor='white')

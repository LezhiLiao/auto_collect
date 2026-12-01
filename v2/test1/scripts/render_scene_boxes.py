from pathlib import Path
import json,itertools,math,os
os.environ.setdefault('MPLCONFIGDIR',str(Path(__file__).resolve().parents[1]/'.cache/matplotlib'))
import numpy as np,matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib import font_manager
from matplotlib.patches import Polygon,Patch
from mpl_toolkits.mplot3d.art3d import Poly3DCollection
import plotly.graph_objects as go
r=Path(__file__).resolve().parents[1];out=r/'outputs'
s=json.loads((out/'scene_boxes.json').read_text());regs=s['regions']
font_manager.fontManager.addfont('/usr/share/fonts/truetype/wqy/wqy-zenhei.ttc')
plt.rcParams.update({'font.family':'WenQuanYi Zen Hei','axes.unicode_minus':False,'font.size':10})
EDGES=[(i,j) for i in range(8) for j in range(i+1,8) if bin(i^j).count('1')==1]
FACES=[[0,1,3,2],[4,5,7,6],[0,1,5,4],[2,3,7,6],[0,2,6,4],[1,3,7,5]]
def vertices(o):
 v=np.array(list(itertools.product([-1,1],repeat=3)),float)*np.array(o['size_m'])/2
 a=math.radians(o.get('yaw_deg',0));rot=np.array([[math.cos(a),-math.sin(a),0],[math.sin(a),math.cos(a),0],[0,0,1]])
 return v@rot.T+o['center_m']
def hull(v):
 from scipy.spatial import ConvexHull
 return v[ConvexHull(v).vertices]
alpha={'object_candidate':.92,'support':.12,'background_roi':.12,'reference':.65,'keepout':.17,'unknown':.035,'robot_current':.06}
labels={'object_candidate':'待采物体候选','background_roi':'重点背景工作区','reference':'标定参考板','keepout':'固定障碍 / 禁区','unknown':'线缆 / 未知区域','robot_current':'机械臂当前姿态','support':'已见支撑面'}
def plot3d(ax):
 for o in regs:
  if o['id'].startswith('robot_link_'):continue
  v=vertices(o);role=o['role']
  p=Poly3DCollection([v[f] for f in FACES],facecolors=o['color'],edgecolors=o['color'],alpha=alpha[role],linewidths=1.0 if role!='support' else .6)
  if role=='unknown':p.set_linestyle('--')
  ax.add_collection3d(p)
  if role in ['object_candidate','reference','keepout'] or o['id']=='robot_base':
   c=np.array(o['center_m']);ax.text(c[0],c[1],v[:,2].max()+.018,o['short_id'],fontsize=10,color='#172b4d')
 points=np.array(s['robot_centerline_m'])
 ax.plot(*points.T,color='#6d7886',lw=6,alpha=.6,marker='o',markersize=7)
 for vec,col,name in [([.19,0,0],'#d14a4a','+X'),([0,.19,0],'#36935a','+Y'),([0,0,.19],'#366fc7','+Z')]:
  ax.quiver(0,0,0,*vec,color=col,linewidth=2,arrow_length_ratio=.12);p=np.array(vec)*1.12;ax.text(*p,name,color=col,fontsize=11)
 ax.set(xlim=(-.70,.68),ylim=(-.83,.28),zlim=(-.08,.72),xlabel='基座 X / m',ylabel='基座 Y / m',zlabel='基座 Z / m')
 ax.set_box_aspect((1.38,1.11,.80));ax.view_init(elev=30,azim=-68);ax.grid(alpha=.2)
 # Figure-level title already identifies the 3D scene.
def plot2d(ax,axes=(0,1),title='俯视 XY',show_robot=False):
 for o in regs:
  if o['role']=='robot_current' and o['id']!='robot_base' and not show_robot:continue
  if o['id'].startswith('robot_link_'):continue
  v=vertices(o)[:,axes];poly=hull(v);role=o['role']
  ax.add_patch(Polygon(poly,facecolor=o['color'],edgecolor=o['color'],alpha=max(alpha[role],.11),lw=1.3,ls='--' if role=='unknown' else '-'))
  if role in ['object_candidate','reference','keepout'] or o['id']=='robot_base':
   c=np.array(o['center_m'])[list(axes)]
   ax.text(*c,o['short_id'],ha='center',va='center',fontsize=9,fontweight='bold',color='#142944')
  if role=='background_roi':
   v=vertices(o)[:,axes];q=v.min(0);ax.text(q[0],q[1]-.024,'W 重点背景',fontsize=10,color='#04899a')
 if axes!=(0,1):
  pts=np.array(s['robot_centerline_m'])[:,axes];ax.plot(*pts.T,color='#7e8895',lw=4,alpha=.65,marker='o',markersize=4)
 ax.plot(0,0,'k+',ms=10,mew=2)
 bounds=[(-.70,.68),(-.83,.28),(-.08,.72)]
 ax.set_xlim(*bounds[axes[0]]);ax.set_ylim(*bounds[axes[1]])
 ax.set_aspect('equal');ax.grid(alpha=.20)
 ax.set_xlabel('XYZ'[axes[0]]+' / m');ax.set_ylabel('XYZ'[axes[1]]+' / m');ax.set_title(title,fontsize=13)
fig=plt.figure(figsize=(16,10),facecolor='#fafbfe')
ax=fig.add_axes([.015,.17,.63,.74],projection='3d');plot3d(ax)
ax2=fig.add_axes([.69,.30,.29,.57]);plot2d(ax2)
fig.suptitle('test1  ·  双视图自动推断的场景区域',fontsize=22,x=.04,ha='left',y=.975,color='#172b4d')
fig.text(.04,.928,'尺度参考：20 mm 方格 / 15 mm 标记  |  坐标为视觉估计基座系  |  长度单位：m',fontsize=12,color='#56667a')
legend=[Patch(facecolor=c,edgecolor=c,alpha=.5,label=l) for c,l in [('#64b752','物体候选 O1–O6'),('#19bdd0','背景工作区 W'),('#376bd4','参考板 B'),('#db4b68','固定障碍 K1–K2'),('#bd78b5','线缆待核实 U1'),('#9ca5ad','机械臂当前姿态')]]
fig.legend(handles=legend,loc='lower center',bbox_to_anchor=(.50,.11),ncol=3,frameon=False,fontsize=11)
fig.text(.04,.075,'O1 绿色方块   O2 橙红方块   O3 黄色方块   O4 绿色盘子   O5 黄色按钮   O6 绿色按钮',fontsize=11)
fig.text(.04,.045,'粗估图：基座位置仍可能有数厘米误差；孔板左边界被裁切，夹爪下方与线缆走向未完全观测。',fontsize=10,color='#6b5664')
fig.savefig(out/'scene_boxes_3d.png',dpi=140,facecolor=fig.get_facecolor());plt.close(fig)
fig,axs=plt.subplots(1,3,figsize=(17,6),facecolor='#fafbfe')
for ax,axes,title in zip(axs,[(0,1),(0,2),(1,2)],['XY 俯视：物体与工作区','XZ：左右与高度','YZ：前后与高度']):plot2d(ax,axes,title)
fig.suptitle('test1 · 区域三视图（估计基座坐标，m）',fontsize=18)
fig.tight_layout(rect=(0,.06,1,.92));fig.text(.04,.025,'彩色：物体  |  青色：背景工作区  |  红色：固定障碍  |  紫色虚线：线缆/未知区  |  灰线：机械臂当前姿态',fontsize=11)
fig.savefig(out/'scene_boxes_views.png',dpi=135,facecolor=fig.get_facecolor());plt.close(fig)
# Standalone, offline interactive artifact.
fig=go.Figure()
seen=set()
for o in regs:
 v=vertices(o);role=o['role'];tri=[]
 for f in FACES:tri.extend([[f[0],f[1],f[2]],[f[0],f[2],f[3]]])
 tri=np.array(tri)
 visible='legendonly' if o['id'].startswith('robot_link_') or role=='unknown' else True
 text=f"{o['short_id']} {o['label']}<br>中心 m: {np.round(o['center_m'],3).tolist()}<br>尺寸 m: {np.round(o['size_m'],3).tolist()}<br>置信级别: {o['confidence']}<br>{o.get('notes','图像推断的物体候选')}"
 fig.add_trace(go.Mesh3d(x=v[:,0],y=v[:,1],z=v[:,2],i=tri[:,0],j=tri[:,1],k=tri[:,2],color=o['color'],opacity=alpha[role],name=o['short_id']+' '+o['label'],text=text,hoverinfo='text',visible=visible,flatshading=True))
 xx=[];yy=[];zz=[]
 for a,b in EDGES:
  xx.extend([v[a,0],v[b,0],None]);yy.extend([v[a,1],v[b,1],None]);zz.extend([v[a,2],v[b,2],None])
 # Edges grouped with their mesh so toggling an item removes both.
 group=o['id'];fig.data[-1].legendgroup=group
 fig.add_trace(go.Scatter3d(x=xx,y=yy,z=zz,mode='lines',line=dict(color=o['color'],width=3),showlegend=False,hoverinfo='skip',legendgroup=group,visible=visible))
pts=np.array(s['robot_centerline_m'])
fig.add_trace(go.Scatter3d(x=pts[:,0],y=pts[:,1],z=pts[:,2],mode='lines+markers',line=dict(color='#7c8796',width=10),marker=dict(size=5),name='机械臂当前姿态示意'))
for vec,col,name in [([.20,0,0],'red','+X'),([0,.20,0],'green','+Y'),([0,0,.20],'blue','+Z')]:
 fig.add_trace(go.Scatter3d(x=[0,vec[0]],y=[0,vec[1]],z=[0,vec[2]],mode='lines+text',text=['',name],line=dict(color=col,width=7),showlegend=False))
fig.update_layout(title=dict(text='test1 · 双视图推断三维区域<br><sup>粗估基座系 / m；拖动旋转，滚轮缩放；右侧图例控制显示。未知区域和机械臂大包络默认隐藏。</sup>',x=.02),scene=dict(aspectmode='data',xaxis_title='X / m',yaxis_title='Y / m',zaxis_title='Z / m',camera=dict(eye=dict(x=1.2,y=-1.8,z=1.25))),margin=dict(l=0,r=0,b=0,t=85),height=850,legend=dict(groupclick='togglegroup'),paper_bgcolor='#fafbfe')
fig.write_html(str(out/'scene_boxes.html'),include_plotlyjs=True,full_html=True,config=dict(displaylogo=False))
# Source images with projected boxes, as an interpretation check, not new measurements.
import cv2
T=np.array(s['frame']['T_base_board']);inv=np.linalg.inv(T)
fig,axs=plt.subplots(1,2,figsize=(18,7.5),facecolor='#fafbfe')
for ax,k,label in zip(axs,['x','y'],['相机看向 +X','相机看向 +Y']):
 c=json.loads((out/('camera_'+k+'.json')).read_text())
 P=np.array(c['K'])@np.column_stack((c['R_world_to_camera'],c['t_world_to_camera']))
 im=cv2.cvtColor(cv2.imread(str(r/'inputs'/(c['stem']+'.jpg'))),cv2.COLOR_BGR2RGB)
 ax.imshow(im)
 for o in regs:
  if o['role'] not in ['object_candidate','background_roi','reference','keepout']:continue
  v=vertices(o);world=np.column_stack((v,np.ones(8)))@inv.T
  p=world@P.T;p=p[:,:2]/p[:,2:3]
  for a,b in EDGES:ax.plot(p[[a,b],0],p[[a,b],1],color=o['color'],lw=1.0,alpha=.8)
  pos=p.mean(0);ax.text(pos[0],p[:,1].min()-35,o['short_id'],fontsize=10,color='white',bbox=dict(facecolor=o['color'],alpha=.85,pad=2,edgecolor='none'))
 ax.set_xlim(0,5712);ax.set_ylim(4284,0);ax.axis('off');ax.set_title(label+' · 估计方块回投影',fontsize=14)
fig.suptitle('test1 · 图像与三维区域对应（回投影是模型结果，非独立验证）',fontsize=17)
fig.tight_layout(rect=(0,0,1,.94));fig.savefig(out/'source_region_overlay.jpg',dpi=130,facecolor=fig.get_facecolor());plt.close(fig)
print('RENDERED',[(p.name,p.stat().st_size) for p in out.iterdir() if p.suffix in ['.png','.html']])

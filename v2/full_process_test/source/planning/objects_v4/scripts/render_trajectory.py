from pathlib import Path
import json,itertools,math
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib import font_manager,colors
from mpl_toolkits.mplot3d.art3d import Poly3DCollection
import plotly.graph_objects as go
from robot_model import Robot,ROOT
import mujoco
font_manager.fontManager.addfont('/usr/share/fonts/truetype/wqy/wqy-zenhei.ttc')
plt.rcParams.update({'font.family':'WenQuanYi Zen Hei','axes.unicode_minus':False,'font.size':10})
out=ROOT/'outputs'
plan=json.loads((out/'execution_plan.json').read_text())
scene=json.loads((ROOT/'../../scene/scene_boxes.json').read_text())
regions=scene['regions']; objects=[r for r in regions if r['role']=='object_candidate']
table_z=scene['frame']['table_surface_z_m']; captures=plan['captures']
points=np.array([v['T_base_camera'] for v in captures])[:,:3,3]
path=np.array([v['camera_position_m'] for v in plan['path_dense']])
heights=points[:,2]-table_z
norm=colors.Normalize(heights.min(),heights.max()); cmap=plt.get_cmap('viridis')
faces=[[0,1,3,2],[4,5,7,6],[0,1,5,4],[2,3,7,6],[0,2,6,4],[1,3,7,5]]
tris=np.array([[f[0],f[i],f[i+1]] for f in faces for i in (1,2)])
def verts(o):
 R=np.array(o['rotation_base_from_box'])
 return np.array(list(itertools.product([-1,1],repeat=3)))*np.array(o['size_m'])/2@R.T+o['center_m']
def box(ax,o,alpha=None):
 v=verts(o);role=o['role']
 c=o.get('color','#94a3b8');alpha=alpha if alpha is not None else (.38 if role=='object_candidate' else .08)
 if role=='keepout':c='#ef6461';alpha=.22
 ax.add_collection3d(Poly3DCollection([v[f] for f in faces],facecolor=c,edgecolor=c,alpha=alpha,linewidth=.65))
def context(ax,labels=True):
 for o in regions:
  if o['role'] in ('object_candidate','support','keepout','reference','background_roi'):box(ax,o)
 if labels:
  for o in objects:
   p=np.array(o['center_m']);ax.text(* (p+[0,0,.04]),o['short_id'],fontsize=9,color='#172c40')
 for d,c,label in [(np.array([.15,0,0]),'#e45756','+X'),(np.array([0,.15,0]),'#228b22','+Y'),(np.array([0,0,.15]),'#357edd','+Z')]:
  ax.quiver(0,0,0,*d,color=c,arrow_length_ratio=.15);ax.text(* (d*1.15),label,color=c,fontsize=9)
 ax.set_xlabel('X / m');ax.set_ylabel('Y / m');ax.set_zlabel('Z / m')
 lo=np.minimum(path.min(axis=0)-.06,[-.53,-1.04,-.07]);hi=np.maximum(path.max(axis=0)+.06,[.66,.23,.67])
 ax.set_xlim(lo[0],hi[0]);ax.set_ylim(lo[1],hi[1]);ax.set_zlim(lo[2],hi[2])
 ax.set_box_aspect(hi-lo);ax.view_init(elev=29,azim=-128)
 ax.grid(alpha=.12)
robot=Robot()
body_names=['base_link','shoulder_link','upper_arm_link','forearm_link','wrist_1_link','wrist_2_link','wrist_3_link']
body_ids=[mujoco.mj_name2id(robot.m,mujoco.mjtObj.mjOBJ_BODY,n) for n in body_names]
def skeleton(v):
 robot.set(np.array(v['q_rad']))
 return np.vstack((robot.d.xpos[body_ids],np.array(v['T_base_camera'])[:3,3]))
fig=plt.figure(figsize=(16,9),facecolor='white')
gs=fig.add_gridspec(2,2,width_ratios=[1.5,1],height_ratios=[1,.31],wspace=.12,hspace=.23)
ax=fig.add_subplot(gs[:,0],projection='3d');context(ax)
ax.plot(*path.T,c='#718096',lw=.55,alpha=.34)
sc=ax.scatter(*points.T,c=heights,cmap=cmap,norm=norm,s=10,alpha=.9,depthshade=False)
for i,v in enumerate(captures):
 if i%12:continue
 T=np.array(v['T_base_camera']);d=T[:3,2]*.035
 ax.quiver(*T[:3,3],*d,color=cmap(norm(heights[i])),linewidth=.7,arrow_length_ratio=.3)
sk=skeleton(captures[0]);ax.plot(*sk.T,'o-',color='#56657c',lw=3,markersize=4,alpha=.65)
ax.scatter(*points[0],s=90,marker='*',c='#e5446d',edgecolor='white',label='规划首个拍摄位姿')
ax.legend(loc='lower left',frameon=False)
ax.set_title('相机光心轨迹 · 真实手眼变换 + 机械臂 IK',loc='left',pad=12,fontweight='bold')
top=fig.add_subplot(gs[0,1])
for o in regions:
 if o['role'] not in ('object_candidate','support','keepout','background_roi'):continue
 v=verts(o)[[0,4,6,2,0]]
 c='#ef6461' if o['role']=='keepout' else o.get('color','#94a3b8')
 top.fill(v[:,0],v[:,1],color=c,alpha=.18);top.plot(v[:,0],v[:,1],c=c,lw=.7)
top.plot(path[:,0],path[:,1],c='#718096',lw=.45,alpha=.4)
top.scatter(points[:,0],points[:,1],c=heights,cmap=cmap,norm=norm,s=9)
for o in objects:top.text(*o['center_m'][:2],o['short_id'],fontsize=9,ha='center',va='center',bbox=dict(fc='white',ec='none',alpha=.75,pad=1))
top.scatter(0,0,c='#40536d',s=90,marker='s');top.text(.025,.02,'机器人基座',fontsize=9)
top.set(xlabel='X / m',ylabel='Y / m',title='俯视：拍摄点与逐段检查后的连接路径')
top.set_aspect('equal');top.set_xlim(min(-.52,path[:,0].min()-.05),max(.62,path[:,0].max()+.05));top.set_ylim(min(-1.03,path[:,1].min()-.05),max(.17,path[:,1].max()+.05));top.grid(alpha=.13)
cb=fig.colorbar(sc,ax=[ax,top],location='right',fraction=.018,pad=.025,shrink=.65)
cb.set_label('拍摄时相机光心高于桌面 / m')
stats=fig.add_subplot(gs[1,1]);stats.axis('off')
s=plan['summary']; cov=plan['coverage']
lines=[f"拍摄点 {len(captures)}  |  连续检查姿态 {s['path_configuration_samples']:,}",
 "相机—目标中心距离：" + " / ".join(str(round(d*100)) for d in sorted(set(v['distance_m'] for v in captures))) + " cm",
 f"拍摄高度：{heights.min()*100:.1f}–{heights.max()*100:.1f} cm 高于桌面",
 f"灰线：移动段；彩点：拍摄；短箭头：相机光轴",
 "全局线缆按保证排除；原相机包络、支架、机器人保留检查。",
 "实测暂停位置起步；结束返回原关节角，无新增绕转。"]
stats.text(0,1,'\n'.join(lines),va='top',linespacing=1.65,color='#30445b')
fig.suptitle('AutoCollect v2 / full_process_test    剩余 174 张 · 40 mm 避让与腕部限幅',x=.06,y=.97,ha='left',fontsize=21,fontweight='bold')
fig.text(.06,.035,'本轮实测配准 + 照片粗几何 · 用户已授权修正后续采 · 物体尺寸与遮挡仍有建模误差',fontsize=10,color='#6b7280')
fig.savefig(out/'camera_trajectory_3d.png',dpi=170,bbox_inches='tight');plt.close(fig)

fig,axs=plt.subplots(2,3,figsize=(16,10),subplot_kw={'projection':'3d'})
for ax,o in zip(axs.ravel(),objects):
 cv=[v for v in captures if v['target']==o['id']];p=np.array([v['T_base_camera'] for v in cv])[:,:3,3];c=np.array(o['center_m'])
 box(ax,o,.6)
 for q in p[::5]:ax.plot(*np.stack([q,c]).T,c='#b8c3cf',lw=.6,alpha=.35)
 ax.scatter(*p.T,c=p[:,2]-table_z,cmap=cmap,norm=norm,s=17,depthshade=False)
 for el in [15,40,80]:
  az=np.linspace(0,2*np.pi,100);rad={15:.16,40:.24,80:.34}[el];e=np.deg2rad(el)
  orbit=np.column_stack((np.cos(az)*rad*np.cos(e),np.sin(az)*rad*np.cos(e),np.full(100,rad*np.sin(e))))+c
  ax.plot(*orbit.T,c='#c4cbd2',ls='--',lw=.6)
 st=cov[o['id']]
 ax.set_title(f"{o['short_id']}  {o['label']} · {len(cv)} 张\n低 {st['low_views']} / 中 {st['middle_views']} / 高 {st['high_views']}  |  最近 {min(v['distance_m'] for v in cv)*100:.0f} cm",fontsize=11)
 ax.set_xlim(c[0]-.36,c[0]+.36);ax.set_ylim(c[1]-.36,c[1]+.36);ax.set_zlim(table_z-.01,c[2]+.37)
 ax.set_box_aspect((.72,.72,.4));ax.view_init(25,-125)
 ax.set_xlabel('X / m',labelpad=2);ax.set_ylabel('Y / m',labelpad=2);ax.set_zlabel('Z / m',labelpad=2)
 ax.tick_params(labelsize=8)
fig.suptitle('各物体视角覆盖：低位近拍、中位侧面、高位俯拍',fontsize=20,y=.97)
fig.text(.04,.025,'虚线为参考采样环；彩点为可达拍摄位置。各物体实际最近距离见覆盖报告；接触桌面的底面未计入覆盖。',fontsize=11,color='#6b7280')
fig.subplots_adjust(top=.88,bottom=.09,wspace=.04,hspace=.28)
fig.savefig(out/'object_view_coverage.png',dpi=160,bbox_inches='tight');plt.close(fig)

fig=go.Figure()
for o in regions:
 if o['role'] not in ('object_candidate','support','keepout','reference','background_roi'):continue
 v=verts(o);role=o['role'];alpha=.55 if role=='object_candidate' else .12
 color='#ef6461' if role=='keepout' else o.get('color','#94a3b8')
 fig.add_trace(go.Mesh3d(x=v[:,0],y=v[:,1],z=v[:,2],i=tris[:,0],j=tris[:,1],k=tris[:,2],color=color,opacity=alpha,name=o['label'],legendgroup='scene',showlegend=True,hovertext=o['label'],hoverinfo='text'))
fig.add_trace(go.Scatter3d(x=path[:,0],y=path[:,1],z=path[:,2],mode='lines',line=dict(color='#94a3b8',width=2),opacity=.45,name='检查后的相机移动路径'))
for o in objects:
 cv=[v for v in captures if v['target']==o['id']];p=np.array([v['T_base_camera'] for v in cv])[:,:3,3]
 hover=[f"#{v['sequence']:03d} · {o['label']}<br>方位 {v['azimuth_deg']}° / 仰角 {v['elevation_deg']}°<br>中心距离 {v['distance_m']:.2f} m<br>桌面上方 {v['T_base_camera'][2][3]-table_z:.3f} m<br>可见代理面 {', '.join(v['visible_faces'])}" for v in cv]
 fig.add_trace(go.Scatter3d(x=p[:,0],y=p[:,1],z=p[:,2],mode='markers',marker=dict(size=3.5,color=p[:,2]-table_z,colorscale='Viridis',cmin=heights.min(),cmax=heights.max(),showscale=o==objects[0],colorbar=dict(title='高度 / m',x=1.01,len=.55)),text=hover,hoverinfo='text',name=o['short_id']+' '+o['label']+' 拍摄点'))
ridx=len(fig.data);sk=skeleton(captures[0])
fig.add_trace(go.Scatter3d(x=sk[:,0],y=sk[:,1],z=sk[:,2],mode='lines+markers',line=dict(color='#334155',width=9),marker=dict(size=4),name='所选位姿：机械臂骨架'))
didx=len(fig.data)
def optical(v):
 T=np.array(v['T_base_camera']);return np.vstack((T[:3,3],T[:3,3]+T[:3,2]*.09))
a=optical(captures[0]);fig.add_trace(go.Scatter3d(x=a[:,0],y=a[:,1],z=a[:,2],mode='lines+markers',line=dict(color='#ef476f',width=7),marker=dict(size=4),name='所选位姿：相机光轴'))
frames=[]
for v in captures:
 sk=skeleton(v);a=optical(v)
 frames.append(go.Frame(name=str(v['sequence']),data=[go.Scatter3d(x=sk[:,0],y=sk[:,1],z=sk[:,2]),go.Scatter3d(x=a[:,0],y=a[:,1],z=a[:,2])],traces=[ridx,didx]))
fig.frames=frames
steps=[dict(method='animate',label=str(v['sequence']),args=[[str(v['sequence'])],dict(mode='immediate',frame=dict(duration=0,redraw=True),transition=dict(duration=0))]) for v in captures]
fig.update_layout(title=dict(text='AutoCollect v2 · 本轮相机中心规划<br><sup>离线几何预览；滑块查看拍摄位姿；场景方块为估计；40 mm 模型间隙；关节连接结构另查；已连接实测起点，腕部限幅 ±150°</sup>',x=.03),template='plotly_white',height=950,margin=dict(l=0,r=190,b=110,t=100),legend=dict(x=1.02,y=1,font=dict(size=11)),scene=dict(xaxis_title='X / m',yaxis_title='Y / m',zaxis_title='Z / m',aspectmode='data',camera=dict(eye=dict(x=-1.4,y=-1.7,z=1.25))),sliders=[dict(active=0,currentvalue=dict(prefix='拍摄序号 '),pad=dict(t=45),steps=steps)])
fig.write_html(out/'camera_trajectory.html',include_plotlyjs=True,full_html=True,auto_open=False)
print('RENDERED camera_trajectory_3d.png object_view_coverage.png camera_trajectory.html',flush=True)

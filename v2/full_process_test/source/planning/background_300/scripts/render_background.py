from pathlib import Path
import json,itertools,math,csv
import numpy as np
from scipy.spatial.transform import Rotation
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib import font_manager,colors
from mpl_toolkits.mplot3d.art3d import Poly3DCollection
import plotly.graph_objects as go
import mujoco
from safe_robot_model import ROOT,Robot
font_manager.fontManager.addfont('/usr/share/fonts/truetype/wqy/wqy-zenhei.ttc');plt.rcParams.update({'font.family':'WenQuanYi Zen Hei','axes.unicode_minus':False,'font.size':10})
out=ROOT/'outputs';plan=json.loads((out/'camera_scan_plan.json').read_text());scene=json.loads((ROOT/'inputs/scene_background.json').read_text());targets=json.loads((ROOT/'inputs/background_targets.json').read_text())
labels=targets['region_labels'];labels['peripheral_context']='外围背景方向'
region_colors={'operation_area':'#dd8c20','observed_table':'#2685b0','wood_table':'#b4865b','robot_bench':'#697e9c','camera_fixture':'#e46575','table_bracket':'#b83b6d','peripheral_context':'#8964bb'}
cap=plan['captures'];points=np.array([v['T_base_camera'] for v in cap])[:,:3,3];path=np.array([v['camera_position_m'] for v in plan['path_dense']])
patch=np.array([p['position_m'] for p in plan['patches']]);count=np.array(plan['patch_view_counts']);bins=np.array(plan['patch_direction_bin_counts'])
faces=[[0,1,3,2],[4,5,7,6],[0,1,5,4],[2,3,7,6],[0,2,6,4],[1,3,7,5]];tris=np.array([[f[0],f[i],f[i+1]] for f in faces for i in [1,2]])
def verts(o):
 R=np.array(o['rotation_base_from_box'])
 return (np.array(list(itertools.product([-1,1],repeat=3)))*np.array(o['size_m'])/2)@R.T+o['center_m']
def background(ax,plot3d=True):
 for o in scene['regions']:
  if o['role'] not in ('support','keepout','reference','background_roi'):continue
  v=verts(o);col=o.get('color','#94a3b8');alpha=.12 if o['role']!='background_roi' else .3
  if plot3d:ax.add_collection3d(Poly3DCollection([v[f] for f in faces],facecolor=col,edgecolor=col,alpha=alpha,linewidth=.65))
  else:
   q=v[[0,4,6,2,0]];ax.fill(q[:,0],q[:,1],color=col,alpha=alpha);ax.plot(q[:,0],q[:,1],c=col,lw=.7)
def setup3d(ax):
 lo=np.minimum(path.min(0)-.06,[-.72,-1.2,-.07]);hi=np.maximum(path.max(0)+.06,[.7,.35,.8])
 ax.set_xlim(lo[0],hi[0]);ax.set_ylim(lo[1],hi[1]);ax.set_zlim(lo[2],hi[2]);ax.set_box_aspect(hi-lo)
 ax.set_xlabel('X / m');ax.set_ylabel('Y / m');ax.set_zlabel('Z / m');ax.view_init(27,-128)
 for d,c,label in [([.15,0,0],'#dc5454','+X'),([0,.15,0],'#2c9b51','+Y'),([0,0,.15],'#3688ca','+Z')]:
  ax.quiver(0,0,0,*d,color=c,arrow_length_ratio=.18);ax.text(*np.array(d)*1.15,label,color=c)
r=Robot();ids=[mujoco.mj_name2id(r.m,mujoco.mjtObj.mjOBJ_BODY,n) for n in ['base_link','shoulder_link','upper_arm_link','forearm_link','wrist_1_link','wrist_2_link','wrist_3_link']]
def skeleton(v):
 r.set(np.array(v['q_rad']));return np.vstack([r.d.xpos[ids],np.array(v['T_base_camera'])[:3,3]])
def optic(v):
 T=np.array(v['T_base_camera']);return np.vstack([T[:3,3],T[:3,3]+T[:3,2]*.12])
fig=plt.figure(figsize=(16,9));gs=fig.add_gridspec(2,2,width_ratios=[1.45,1],height_ratios=[1,.35],wspace=.13,hspace=.22)
ax=fig.add_subplot(gs[:,0],projection='3d');background(ax);setup3d(ax)
ax.plot(*path.T,c='#7b8794',alpha=.4,lw=.6)
for region in region_colors:
 indices=[i for i,v in enumerate(cap) if v['region']==region]
 if not indices:continue
 p=points[indices];ax.scatter(*p.T,c=region_colors[region],s=13,label=f"{labels[region]} · {len(indices)}",depthshade=False)
 for i in indices[::max(1,len(indices)//10)]:
  T=np.array(cap[i]['T_base_camera']);ax.quiver(*T[:3,3],*(T[:3,2]*.06),color=region_colors[region],arrow_length_ratio=.25,linewidth=.7)
sk=skeleton(cap[0]);ax.plot(*sk.T,'o-',c='#445973',lw=3,ms=4,alpha=.6)
ax.set_title('相机光心与朝向 · 灰线为通过检查的移动段',loc='left',pad=15,fontweight='bold')
ax.legend(loc='lower left',fontsize=9,frameon=False)
top=fig.add_subplot(gs[0,1]);background(top,False)
top.plot(path[:,0],path[:,1],c='#9aa4af',alpha=.25,lw=.5)
for region in region_colors:
 indices=[i for i,v in enumerate(cap) if v['region']==region];p=points[indices]
 if len(p):top.scatter(p[:,0],p[:,1],c=region_colors[region],s=10)
top.scatter(patch[:,0],patch[:,1],c=['#e25050' if n==0 else '#67bdb2' for n in count],s=3,alpha=.6)
for o in scene['regions']:
 if o['id'] in ['background_roi','wood_table','robot_bench','camera_fixture']:
  top.text(*np.array(o['center_m'])[:2],{'background_roi':'重点操作区','wood_table':'外围木桌面','robot_bench':'支撑台','camera_fixture':'固定支架'}[o['id']],fontsize=9,ha='center',bbox=dict(fc='white',alpha=.8,ec='none',pad=1))
top.set_aspect('equal');top.set_xlabel('X / m');top.set_ylabel('Y / m');top.set_title('俯视：操作区优先，补充外围背景')
top.grid(alpha=.15)
stats=fig.add_subplot(gs[1,1]);stats.axis('off');s=plan['summary']
focus=sum(v['region']=='operation_area' for v in cap);context=sum(v['kind']=='context' for v in cap)
text=f"共 {len(cap)} 个拍摄点：操作区 {focus} / 其他表面 {len(cap)-focus-context} / 外围方向 {context}\n移动路程 {s['camera_path_length_m']:.1f} m · 检查姿态 {s['path_configuration_samples']:,}\n预案假设六个物体已移走；实际清场尚待用户完成。\n紫色为黑布/遮挡物等外围方向，深度未重建。\n支撑箱/台仅包含已见局部，不声称覆盖背面和底部。"
stats.text(0,1,text,va='top',linespacing=1.65,color='#35465c')
fig.suptitle('AutoCollect v2 / full_process_test    背景采集轨迹 · 300 张 / 4 cm',x=.05,y=.97,ha='left',fontsize=22,fontweight='bold')
fig.text(.05,.025,'离线方案 · 本轮已验证手眼与UR5e模型 · 腕部限幅±150° · 预计物体阶段停放位起步；清场及实际起点待确认',color='#6b7280')
fig.savefig(out/'background_trajectory_3d.png',dpi=170,bbox_inches='tight');plt.close(fig)

fig=plt.figure(figsize=(15,8));ax=fig.add_subplot(121);background(ax,False)
sc=ax.scatter(patch[:,0],patch[:,1],c=np.minimum(bins,8),cmap='viridis',s=23,vmin=0,vmax=8,zorder=3)
miss=count==0;ax.scatter(patch[miss,0],patch[miss,1],c='#e24b4b',s=33,marker='x',label='尚未覆盖的代理点',zorder=4)
ax.set_xlim(-.78,.72);ax.set_ylim(-1.24,.32);ax.set_aspect('equal');ax.set_xlabel('X / m');ax.set_ylabel('Y / m');ax.set_title('表面采样点俯视投影 · 可见方向数量');ax.grid(alpha=.12)
fig.colorbar(sc,ax=ax,shrink=.55,pad=.05,label='不同观察方向分组数');ax.legend(frameon=True,loc='upper left',fontsize=9)
tx=fig.add_subplot(122);tx.axis('off')
rows=[]
for key,v in plan['coverage'].items():
 rows.append([labels[key],f"{v['samples_seen']} / {v['proxy_samples']}",f"{v['coverage_fraction']*100:.1f}%",f"{v['samples_seen_from_3_direction_bins']}"])
table=tx.table(cellText=rows,colLabels=['区域','可见代理点','覆盖率','≥3 方向点'],cellLoc='center',colWidths=[.36,.24,.18,.22],loc='upper center',bbox=[0,.35,1,.55]);table.auto_set_font_size(False);table.set_fontsize(11)
for (i,j),cell in table.get_celld().items():
 cell.set_edgecolor('#e1e7ed');cell.set_facecolor('#eaf2f6' if i==0 else ('#f7fafc' if i%2 else 'white'))
tx.text(0,.25,'红叉表示尚未覆盖的代理点，保留实际预测缺口。\n外围黑布/遮挡物只提供方向视点，不计入上述覆盖率。\n遮挡、视角和可达性均可能造成缺口；图外和箱底未知。',va='top',linespacing=1.8,color='#526273')
fig.suptitle('背景覆盖检查：优先操作区，明确外围缺口',fontsize=21,y=.96)
fig.subplots_adjust(top=.88,bottom=.09,wspace=.12)
fig.savefig(out/'background_coverage.png',dpi=170,bbox_inches='tight');plt.close(fig)

fig=go.Figure()
for o in scene['regions']:
 if o['role'] not in ('support','keepout','reference','background_roi'):continue
 v=verts(o);fig.add_trace(go.Mesh3d(x=v[:,0],y=v[:,1],z=v[:,2],i=tris[:,0],j=tris[:,1],k=tris[:,2],color=o['color'],opacity=.15 if o['role']!='background_roi' else .3,name=o['label'],hoverinfo='name',showlegend=True))
fig.add_trace(go.Scatter3d(x=path[:,0],y=path[:,1],z=path[:,2],mode='lines',line=dict(color='#a5afb9',width=2),opacity=.45,name='通过检查的连接路径'))
for region in region_colors:
 indices=[i for i,v in enumerate(cap) if v['region']==region];p=points[indices]
 if not len(p):continue
 h=[f"#{cap[i]['sequence']} {labels[region]}<br>可见代理点 {len(cap[i]['visible_patches'])}<br>方向提示 {cap[i].get('context_label','已建模表面')}<br>相机 Z={points[i,2]:.3f} m" for i in indices]
 fig.add_trace(go.Scatter3d(x=p[:,0],y=p[:,1],z=p[:,2],mode='markers',marker=dict(size=4,color=region_colors[region]),name=labels[region],text=h,hoverinfo='text'))
fig.add_trace(go.Scatter3d(x=patch[:,0],y=patch[:,1],z=patch[:,2],mode='markers',marker=dict(size=2,color=np.minimum(bins,8),colorscale='Viridis',cmin=0,cmax=8),name='表面观察方向数量',visible='legendonly',text=[f"{labels[p['region']]}<br>可见视点 {count[i]} / 方向分组 {bins[i]}" for i,p in enumerate(plan['patches'])],hoverinfo='text'))
ri=len(fig.data);sk=skeleton(cap[0]);fig.add_trace(go.Scatter3d(x=sk[:,0],y=sk[:,1],z=sk[:,2],mode='lines+markers',line=dict(color='#334155',width=9),marker=dict(size=4),name='当前选择位姿骨架'))
oi=len(fig.data);a=optic(cap[0]);fig.add_trace(go.Scatter3d(x=a[:,0],y=a[:,1],z=a[:,2],mode='lines+markers',line=dict(color='#df486b',width=7),name='相机光轴'))
frames=[]
for v in cap:
 sk=skeleton(v);a=optic(v);frames.append(go.Frame(name=str(v['sequence']),data=[go.Scatter3d(x=sk[:,0],y=sk[:,1],z=sk[:,2]),go.Scatter3d(x=a[:,0],y=a[:,1],z=a[:,2])],traces=[ri,oi]))
fig.frames=frames
steps=[dict(method='animate',label=str(v['sequence']),args=[[str(v['sequence'])],dict(mode='immediate',frame=dict(duration=0,redraw=True),transition=dict(duration=0))]) for v in cap]
fig.update_layout(title=dict(text='AutoCollect v2 / full_process_test · 背景轨迹 · 300 张 / 4 cm<br><sup>清场后预案，尚未执行；操作区优先；外围方向不代表已重建几何；未执行硬件运动</sup>',x=.03),template='plotly_white',height=950,margin=dict(l=0,r=200,b=110,t=100),legend=dict(x=1.02,y=1,font=dict(size=11)),scene=dict(xaxis_title='X / m',yaxis_title='Y / m',zaxis_title='Z / m',aspectmode='data',camera=dict(eye=dict(x=-1.4,y=-1.7,z=1.3))),sliders=[dict(active=0,currentvalue=dict(prefix='拍摄序号 '),pad=dict(t=45),steps=steps)])
fig.write_html(out/'background_trajectory.html',include_plotlyjs=True,full_html=True)
with (out/'capture_views.csv').open('w',newline='') as f:
 writer=csv.writer(f);writer.writerow(['sequence','region','kind','camera_x_m','camera_y_m','camera_z_m','qx','qy','qz','qw']+['controller_q'+str(i)+'_rad' for i in range(6)])
 for v in cap:
  T=np.array(v['T_base_camera']);writer.writerow([v['sequence'],v['region'],v['kind']]+T[:3,3].tolist()+Rotation.from_matrix(T[:3,:3]).as_quat().tolist()+v['q_rad'])
print('BACKGROUND_RENDERED',flush=True)

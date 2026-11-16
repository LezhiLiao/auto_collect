from pathlib import Path
import json,numpy as np,hashlib
import matplotlib;matplotlib.use('Agg')
import matplotlib.pyplot as plt
import check_model as m
p=Path('/dev/shm/replan_2f85');r=json.loads((p/'replanned_trajectory.json').read_text());route=r['route_from_staging'];q=np.array([v['q_rad'] for v in route]);limit=np.array([2*np.pi,2*np.pi,np.pi,2*np.pi,2*np.pi,2*np.pi]);assert np.all(abs(q)<limit)
conv=lambda pts:(np.asarray(pts)-m.origin)@m.axes*100
cams=np.array([(m.robot.fk(v)@m.offset@m.hand)[:3,3] for v in q]);cs=conv(cams);actual=np.array(r['initial_state']['q_rad']);first=conv((m.robot.fk(actual)@m.offset@m.hand)[:3,3]);ss=conv(m.support);poly=np.array(m.scene['table_polygon_xy_m'])*100;fig=plt.figure(figsize=(13,6));ax=fig.add_subplot(121,projection='3d');ax.scatter(*ss.T,s=1,alpha=.15,c='gray');ax.plot(*cs.T,c='orange',lw=.7);ax.scatter(*cs[0],c='blue',s=45);ax.plot(*np.array([first,cs[0]]).T,c='red',ls='--',lw=2,label='Unapproved initial exit');ax.scatter(*first,c='red',s=45);ax.set(xlabel='Table X cm',ylabel='Table Y cm',zlabel='Table Z cm');ax.legend();ax=fig.add_subplot(122);ax.fill(poly[:,0],poly[:,1],color='gray',alpha=.15);ax.scatter(ss[:,0],ss[:,1],s=1,c='gray',alpha=.25);ax.plot(cs[:,0],cs[:,1],c='orange',lw=.7);ax.scatter(cs[:,0],cs[:,1],s=10,c='orange');ax.plot([first[0],cs[0,0]],[first[1],cs[0,1]],'r--',lw=2);ax.scatter(*first[:2],c='red',s=60,label='Current');ax.scatter(*cs[0,:2],c='blue',s=60,label='Staging');ax.set(xlabel='Table X cm',ylabel='Table Y cm');ax.axis('equal');ax.legend();fig.suptitle(f"2F85 replan: {r['capture_stops']} capture poses; current-to-staging NOT approved\nLines join waypoints for display; execution candidates use sampled joint interpolation");fig.tight_layout();fig.savefig(p/'replanned_positions.png',dpi=160)
r['joint_limits_pass']=True;r['camera_span_table_cm']=np.ptp(cs[1:],axis=0).tolist();r['normal_route_min_support_clearance_m']=min(v['minimum_support_clearance_after_7cm_padding_m'] for v in r['segment_audits']);(p/'replanned_trajectory.json').write_text(json.dumps(r,indent=2))
(p/'README_zh.md').write_text(f'''# 2F-85 修正及重新规划

用户确认实机 Robotiq 2F-85；只读 GET POS 返回 3，接近张开。使用现有 MuJoCo Menagerie 2F85 名义张开模型的逐部件包络（薄安装底板使用覆盖其完整包围盒的细网格球包络，其他部件使用包络胶囊），增加 15 mm 几何余量和 2.5 mm 采样余量。可见指尖深度与名义网格最近顶点距离 p50=5.4 mm、p95=10.9 mm；这不能验证所有隐藏安装几何。未改变机器人 TCP。

前两帧支架掩码包含少量腕部白色相机支架，依据图像删除这些明确误标的像素，原始数据保留。其余支架点云、额外 70 mm 不确定性余量、腕部相机 75 mm 球包络均保留。

从当前姿态提出侧后方退让的暂存位姿，Base 平移量 {r['staging_tcp_offset_base_m']} m。注意：当前姿态对膨胀支架包络的最小间距为 {r['initial_min_support_clearance_after_7cm_padding_m']*1000:.2f} mm（负值）。虽然候选退出路径逐渐增加间距，这段仍未通过正常检查，不可直接执行。

从暂存位姿开始重新排序、逐段采样检查，得到 {r['capture_stops']} 个拍摄位姿；剔除 {len(r['rejected_views'])} 个端点，未连接 {len(r['unconnected_views'])} 个候选。正常连接按 <=0.005 rad 关节步长检查，最小支架余量（扣除 70 mm 膨胀及部件半径后）为 {r['normal_route_min_support_clearance_m']*1000:.1f} mm。关节限位通过。位置跨度 {r['camera_span_table_cm']} cm。

replanned_trajectory.json 明确分开未通过的当前→暂存连接与暂存后的采集路线；real_execution_ready=false。没有发送机器人或夹爪运动指令。线缆扫掠和当前场景完整性仍未完成验证。不能把模型膨胀区的重叠解释为实物已经碰撞，也不能将其忽略后声称全路径通过。

图中红色虚线是未通过的起点退出，橙色为重新连接的采集位姿。图片为位姿连线示意；实际候选连接为关节插值采样。

脚本依赖原工作区机器人模型、/dev/shm/video_plan 的原计划与场景；非独立执行程序。数据永久保存在服务器，此处只用内存目录缓存。
''')
print(json.dumps({k:r[k] for k in ['capture_stops','joint_limits_pass','camera_span_table_cm','normal_route_min_support_clearance_m','coverage']},indent=2))

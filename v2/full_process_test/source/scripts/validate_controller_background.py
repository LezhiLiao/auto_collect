import json,socket,time,urllib.request,hashlib,math
ROOT='http://127.0.0.1:49261/'
def fetch(p):return urllib.request.urlopen(ROOT+p,timeout=10).read()
def bridge(command):
 r=urllib.request.Request('http://127.0.0.1:33261/',data=json.dumps({'command':command}).encode(),headers={'Content-Type':'application/json'})
 return json.load(urllib.request.urlopen(r,timeout=10))
assert json.loads(fetch('objects/progress.json'))['status']=='complete','Never run controller queries during object execution'
assert json.loads(fetch('background/clearance_record.json'))['objects_removed'],'Background must be cleared first'
before=bridge('state')
assert before['state']['robot_mode']==7, 'Robot must already be powered and RUNNING; do not power on automatically'
assert before['state']['safety_mode']==1 and max(map(abs,before['state']['qd_rad_s']))<.003
assert before['dashboard']['running']=='Program running: false',before
raw=fetch('planning/background_300/outputs/camera_scan_plan.json');plan=json.loads(raw)
requests=json.loads(fetch('planning/background_300/outputs/controller_check_requests.json'))
def query(lines,expected):
 with socket.socket() as listener:
  listener.bind(('192.168.10.100',0));listener.listen(1);listener.settimeout(8)
  script=['def autocollect_readonly_plan_check():','  if socket_open("192.168.10.100", '+str(listener.getsockname()[1])+', "ac_validate"):']+['    '+l for l in lines]+['    socket_close("ac_validate")','  end','end']
  with socket.create_connection(('192.168.10.110',30002),timeout=2) as s:s.sendall(('\n'.join(script)+'\n').encode())
  conn,_=listener.accept();conn.settimeout(10)
  with conn:
   chunks=[]
   while True:
    b=conn.recv(65536)
    if not b:break
    chunks.append(b)
  vals=[]
  for v in b''.join(chunks).decode().splitlines():
   v=v.strip()
   vals.append(v=='True' if v in ['True','False'] else json.loads(v[1:] if v.startswith('p[') else v))
  assert len(vals)==expected,(len(vals),expected)
  return vals
def send(expr):return 'socket_send_line(to_str('+expr+'), "ac_validate")'
tcp_offset=query([send('get_tcp_offset()')],1)[0]
assert max(map(abs,tcp_offset))<1e-6,('active TCP changed',tcp_offset)
rows=[];waypoint_rows=[];t0=time.monotonic()
for start in range(0,len(requests['captures']),20):
 batch=requests['captures'][start:start+20];lines=[]
 for c in batch:
  q=json.dumps(c['q_rad']);pose='p'+json.dumps(c['flange_pose']);args=pose+', '+q+', 0.000001, 0.000001, p[0,0,0,0,0,0]'
  lines.extend([send('is_within_safety_limits('+q+')'),'ok = get_inverse_kin_has_solution('+args+')',send('ok'),'if ok:', '  '+send('get_inverse_kin('+args+')'),'else:', '  '+send('[999,999,999,999,999,999]'),'end'])
 vals=query(lines,len(batch)*3)
 for i,c in enumerate(batch):
  safe,ik,qi=vals[i*3:i*3+3];err=max(abs((a-b+math.pi)%(2*math.pi)-math.pi) for a,b in zip(qi,c['q_rad']))
  rows.append([c['capture_index'],safe,ik,err])
for start in range(0,len(requests['control_waypoints']),60):
 batch=requests['control_waypoints'][start:start+60]
 vals=query([send('is_within_safety_limits('+json.dumps(q)+')') for q in batch],len(batch))
 waypoint_rows.extend([[start+i,ok] for i,ok in enumerate(vals)])
after=bridge('state')
assert max(abs(a-b) for a,b in zip(before['state']['q_rad'],after['state']['q_rad']))<.001,'Robot moved during read-only validation'
failed=[x for x in rows if not (x[1] and x[2] and x[3]<.002)]
bad_wp=[x for x in waypoint_rows if not x[1]]
print(json.dumps({'tcp_offset':tcp_offset,'status':'passed' if not failed and not bad_wp else 'failed','hardware_motion_commands_sent':0,'plan_sha256':hashlib.sha256(raw).hexdigest(),'capture_count':len(rows),'control_waypoint_count':len(waypoint_rows),'max_inverse_joint_difference_rad':max(x[3] for x in rows),'failed_captures':failed,'failed_control_waypoints':bad_wp,'elapsed_s':time.monotonic()-t0,'capture_columns':['capture_index','controller_safe','controller_ik_solution','max_joint_difference_mod2pi_rad'],'capture_results':rows,'control_waypoint_results':waypoint_rows,'state_before':before,'state_after':after}))

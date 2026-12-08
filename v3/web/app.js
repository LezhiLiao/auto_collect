'use strict';
const $=id=>document.getElementById(id);let token=sessionStorage.getItem('autocollect_token')||'',runId=null,plan=null,lastHash=null,pendingKey='',yaw=-.65,pitch=.65,zoom=1,points=[],selected=null; $('token').value=token;
let pollBusy=false,currentCompleted=new Set(),draftPlan=false;const dirtyFields=new Set();
const stages=[['scene_inference','场景理解'],['preflight','设备与曝光检查'],['handeye','手眼与可视区'],['objects','物体规划与采集'],['awaiting_clearance','移除物体 / 清场'],['background','背景规划与采集'],['completed','停靠与审计']];
$('steps').innerHTML=stages.map((s,i)=>`<div class="step" data-stage="${s[0]}"><span>${String(i+1).padStart(2,'0')}</span>${s[1]}</div>`).join('');
async function api(path,body){
  const r=await fetch('/api'+path,{method:body===undefined?'GET':'POST',cache:'no-store',signal:AbortSignal.timeout(3000),headers:{Authorization:'Bearer '+token,'Content-Type':'application/json'},body:body===undefined?undefined:JSON.stringify(body)});
  const d=await r.json();if(!r.ok)throw Error(d.error||r.status);return d;
}
const formFields={'mode':['mode',String],'control-mode':['control_mode',String],'control-host':['control_host',v=>v||null],'speed':['speed',Number],'robot-setup':['robot_setup',String],'object-images':['object_images',Number],'background-images':['background_images',Number],'focus-ratio':['focus_ratio',Number],'background-include':['background_include',v=>v.split(',').map(x=>x.trim()).filter(Boolean)],'target-minutes':['target_minutes',Number]};
for(const id of Object.keys(formFields))$(id).addEventListener('input',()=>dirtyFields.add(id));
function fillForm(c){
 const values={'mode':c.mode,'control-mode':c.robot.control.mode,'control-host':c.robot.control.host||'','speed':c.robot.joint_speed_rad_s,'robot-setup':c.robot.setup||'single','object-images':c.planning.objects.count,'background-images':c.planning.background.count,'focus-ratio':c.planning.background.operation_ratio,'background-include':(c.planning.background.include||[]).join(','),'target-minutes':(c.workflow.target_seconds||1800)/60};
 for(const [id,value] of Object.entries(values))if(!dirtyFields.has(id))$(id).value=value;
}
function formOverrides(){return Object.fromEntries([...dirtyFields].map(id=>[formFields[id][0],formFields[id][1]($(id).value)]));}
$('config').addEventListener('change',async()=>{try{fillForm((await api('/config/resolve',{config_yaml:$('config').value})).resolved);}catch(e){error(e);}});

function error(e){$('form-error').textContent=e.message||String(e);}
$('connect').onclick=async()=>{token=$('token').value.trim();try{const c=await api('/config');$('config').value=c.yaml;dirtyFields.clear();fillForm(c.resolved);sessionStorage.setItem('autocollect_token',token);$('connection').textContent='已连接';$('form-error').textContent='';const d=await api('/runs');if(d.runs.length){runId=d.runs[d.runs.length-1].id;await poll();}}catch(e){$('connection').textContent='连接失败';error(e);}};
async function photo(id,direction){const f=$(id).files[0];if(!f)return null;if(f.size>12*1024*1024)throw Error('每张照片最大12MiB');const value=await new Promise((resolve,reject)=>{const r=new FileReader();r.onload=()=>resolve(r.result);r.onerror=reject;r.readAsDataURL(f);});return{direction:$(direction).value,data:value.split(',')[1]};}
$('start').onclick=async()=>{try{$('form-error').textContent='';const photos=(await Promise.all([photo('photo-a','direction-a'),photo('photo-b','direction-b')])).filter(Boolean);const scene=$('scene').value.trim();const d=await api('/runs',{config_yaml:$('config').value,scene:scene?JSON.parse(scene):null,global_photos:photos,overrides:formOverrides()});runId=d.id;lastHash=null;pendingKey='';await poll();}catch(e){error(e);}};
$('stop').onclick=async()=>{try{await api(`/runs/${runId}/stop`,{});$('state').textContent='已请求停止，等待设备端确认';}catch(e){error(e);}};
$('phase-view').onchange=()=>{lastHash=null;poll();};
async function poll(){
 if(!runId||pollBusy)return;pollBusy=true;const requestedRun=runId,requestedPhase=$('phase-view').value;
 try{
  const r=await api('/runs/'+requestedRun);if(runId!==requestedRun)return;
  $('connection').textContent='页面已同步 '+new Date().toLocaleTimeString();
  $('run-title').textContent=runId;$('mode-label').textContent=r.mode==='demo'?'DEMO · 无硬件':'REAL · Worker 控制';
  $('state').textContent=r.state+(r.phase?' / '+r.phase:'');$('stop').disabled=['completed','failed','interrupted','recovery_required'].includes(r.state);
  for(const [phase,prefix] of [['objects','object'],['background','background']]){
   const n=r.progress[phase]||0,max=r.capture_targets?.[phase]||r.plans[phase]?.expected_count||0;
   $(prefix+'-count').textContent=n+' / '+(max||'—');$(prefix+'-progress').value=max?n/max*100:0;
  }
  document.querySelectorAll('.step').forEach(x=>x.classList.toggle('active',x.dataset.stage===r.state||x.dataset.stage===r.phase));
  const tasks=(r.tasks||[]).filter(t=>['queued','running'].includes(t.status));
  $('worker-health').textContent=tasks.length?tasks.map(t=>`${t.kind}: ${t.health==='stale'?'状态过期':t.health==='lost'?'失联，实际设备状态未知':t.health==='waiting_worker'?'等待 worker':t.health} · 心跳 ${t.heartbeat_age_seconds.toFixed(1)}s`).join(' / '):(r.mode==='demo'?'DEMO 无硬件 worker':'当前无执行中任务');
  const perf=r.performance||{};
  $('performance').textContent=`已用 ${((perf.elapsed_seconds||0)/60).toFixed(1)} / ${((perf.target_seconds||1800)/60).toFixed(0)} 分钟 · 当前阶段 ${(perf.stage_elapsed_seconds||0).toFixed(0)}s · 距业务进展 ${(perf.last_progress_age_seconds||0).toFixed(0)}s`+(perf.budget_exceeded?' · 已超时间目标':'');
  $('agent-state').textContent=JSON.stringify({state:r.state,activities:r.activities,plans:r.plans,previews:r.previews,reports:r.reports},null,2);
  const q=r.questions.filter(q=>q.answer===null),key=q.map(q=>q.id).join(',');if(key!==pendingKey){pendingKey=key;renderQuestions(q);}
  $('question-count').textContent=q.length?`${q.length} 项待回复`:'暂无待回复';
  $('log').textContent=r.events.map(e=>new Date(e.time*1000).toLocaleTimeString()+'  '+e.kind+'  '+JSON.stringify(e.data)).join('\n');$('log').scrollTop=$('log').scrollHeight;
  const ph=$('phase-view').value;if(ph!==requestedPhase)return;
  const hash=r.plans[ph]?.plan_hash||(r.previews?.[ph]?`draft:${ph}:${r.previews[ph].revision}`:null);
  currentCompleted=new Set(r.completed_view_ids?.[ph]||[]);
  if(hash&&hash!==lastHash){const next=await api(`/runs/${runId}/plan/${ph}`);if(runId!==requestedRun||$('phase-view').value!==ph)return;plan=next;lastHash=hash;draftPlan=hash.startsWith('draft:');$('empty-preview').style.display='none';}
  draw();
  $('coverage').textContent=ph==='background'&&plan?.background_scope?'背景未观察类别：'+(plan.background_scope.not_observed.join(', ')||'无'):draftPlan?'灰色：规划草案，尚不能执行':plan?.coverage?'计划覆盖：'+Object.entries(plan.coverage).map(([id,c])=>`${id} ${JSON.stringify(c.angle_counts||{})}`).join(' / '):'';
  $('overlap').textContent=['objects','background'].map(k=>`${k}: `+(r.plans[k]?'已验证 '+r.plans[k].expected_count+' 点':r.previews?.[k]?'草案 '+r.previews[k].accepted+' 点':'待规划')).join(' / ');
 }catch(e){$('connection').textContent='页面连接中断 · 数据可能过期';$('worker-health').textContent='设备状态未知，请勿根据旧计数判断仍在采集';error(e);}
 finally{pollBusy=false;}
}

function renderQuestions(qs){const root=$('questions');root.replaceChildren();if(!qs.length){const p=document.createElement('p');p.className='muted';p.textContent='当前无需操作，agent 会在这里报告问题。';root.append(p);return;}for(const q of qs){const el=document.createElement('div');el.className='question';const p=document.createElement('p');p.textContent=q.title;el.append(p);if(q.plan_hash){const h=document.createElement('div');h.className='hash';h.textContent='版本 '+q.plan_hash;el.append(h);}const input=document.createElement('input');input.placeholder=q.kind==='plan_review'?'批准 / 拒绝':q.kind==='clearance'?'已清场':'输入回答';const button=document.createElement('button');button.textContent='发送回答';button.onclick=async()=>{try{await api(`/runs/${runId}/answer`,{question_id:q.id,answer:input.value,plan_hash:q.plan_hash});pendingKey='';await poll();}catch(e){error(e);}};el.append(input,button);root.append(el);}}
const canvas=$('trajectory'),ctx=canvas.getContext('2d');
function project(p){let x=p[0]-.5,y=p[1],z=p[2]-.25;const xx=Math.cos(yaw)*x-Math.sin(yaw)*y,yy=Math.sin(yaw)*x+Math.cos(yaw)*y;const y2=Math.cos(pitch)*yy-Math.sin(pitch)*z;const depth=Math.sin(pitch)*yy+Math.cos(pitch)*z;const s=Math.min(canvas.clientWidth,canvas.clientHeight)*.72*zoom;return[canvas.clientWidth*.5+xx*s,canvas.clientHeight*.54-y2*s,depth];}
function line(a,b,color,width=1){a=project(a);b=project(b);ctx.beginPath();ctx.moveTo(a[0],a[1]);ctx.lineTo(b[0],b[1]);ctx.strokeStyle=color;ctx.lineWidth=width;ctx.stroke();}
function box(lo,hi,color){const v=[];for(let i=0;i<8;i++)v.push([i&1?hi[0]:lo[0],i&2?hi[1]:lo[1],i&4?hi[2]:lo[2]]);for(let i=0;i<8;i++)for(let j=i+1;j<8;j++)if([1,2,4].includes(i^j))line(v[i],v[j],color);}
function draw(){const dpr=window.devicePixelRatio||1;canvas.width=canvas.clientWidth*dpr;canvas.height=canvas.clientHeight*dpr;ctx.setTransform(dpr,0,0,dpr,0,0);ctx.clearRect(0,0,canvas.clientWidth,canvas.clientHeight);if(!plan)return;const s=plan.scene,t=s.table,lo=t.min_xy_m||[.1,-.5],hi=t.max_xy_m||[1,.5],z=t.z_m;for(let i=0;i<=10;i++){const v=i/10;line([lo[0]+v*(hi[0]-lo[0]),lo[1],z],[lo[0]+v*(hi[0]-lo[0]),hi[1],z],'#cfd8c6');line([lo[0],lo[1]+v*(hi[1]-lo[1]),z],[hi[0],lo[1]+v*(hi[1]-lo[1]),z],'#cfd8c6');}for(const b of s.keepouts||[])box(b.min_m,b.max_m,'#bc7665');for(const b of s.objects||[]){box(b.center_m.map((v,i)=>v-b.size_m[i]/2),b.center_m.map((v,i)=>v+b.size_m[i]/2),'#6e9ab7');}line([0,0,z],[.2,0,z],'#a96c58',2);line([0,0,z],[0,.2,z],'#658364',2);line([0,0,z],[0,0,z+.2],'#7291a8',2);let prev=null;points=plan.views.map(v=>({v,p:project(v.T_base_camera.map(row=>row[3]).slice(0,3))}));for(const {v} of points){const p=v.T_base_camera.map(r=>r[3]).slice(0,3);if(prev)line(prev,p,'#bcc6b5',.55);prev=p;}if(selected?.robot_preview){const r=selected.robot_preview;for(let i=1;i<r.links.length;i++)line(r.links[i-1],r.links[i],'#48585c',3);for(const b of r.collision_boxes)box(b.min_m,b.max_m,'#8a9c9b');}for(const {v,p} of [...points].sort((a,b)=>a.p[2]-b.p[2])){ctx.beginPath();ctx.arc(p[0],p[1],3.5,0,Math.PI*2);ctx.fillStyle=currentCompleted.has(v.view_id)?'#24934f':draftPlan?'#a7aca8':v.group==='context'?'#c18d45':'#568bb2';ctx.fill();}}
let drag=null,moved=false;canvas.onpointerdown=e=>{drag=[e.clientX,e.clientY];moved=false;canvas.setPointerCapture(e.pointerId);};canvas.onpointermove=e=>{if(!drag)return;const dx=e.clientX-drag[0],dy=e.clientY-drag[1];if(Math.abs(dx)+Math.abs(dy)>1)moved=true;yaw+=dx*.008;pitch=Math.max(-1.4,Math.min(1.4,pitch+dy*.008));drag=[e.clientX,e.clientY];draw();};canvas.onpointerup=e=>{drag=null;if(moved||!plan)return;const r=canvas.getBoundingClientRect(),x=e.clientX-r.left,y=e.clientY-r.top;const near=points.map(p=>({...p,d:Math.hypot(p.p[0]-x,p.p[1]-y)})).sort((a,b)=>a.d-b.d)[0];if(near&&near.d<18){const v=near.v;selected=v;draw();$('point-detail').textContent=`#${v.index} · ${v.target.id} · ${v.view_type} · 光心Z ${((v.actual_camera_z_m??v.T_base_camera[2][3])*100).toFixed(1)}cm`+(v.actual_gripper_gap_m!==undefined?` · 夹爪最低点距物体顶 ${(v.actual_gripper_gap_m*100).toFixed(1)}cm`:'')+(v.direction_only?' · 远处深度未知，仅方向性观察':'');}};canvas.onwheel=e=>{e.preventDefault();zoom=Math.max(.4,Math.min(4,zoom*Math.exp(-e.deltaY*.001)));draw();};window.addEventListener('resize',draw);setInterval(poll,1000);draw();if(token)$('connect').click();

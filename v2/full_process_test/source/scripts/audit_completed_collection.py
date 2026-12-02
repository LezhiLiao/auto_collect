from pathlib import Path
import json,csv,collections,datetime,urllib.request,numpy as np
ROOT=Path('/data/user/TwinAligner/project/auto_collect/v2/full_process_test')
now=datetime.datetime.now(datetime.timezone.utc).isoformat()
phases={}
for phase,target in [('objects',452),('background',300)]:
 D=ROOT/phase/'scan';progress=json.loads((ROOT/phase/'progress.json').read_text());summary=json.loads((D/'summary.json').read_text())
 assert progress['status']==summary['status']=='complete' and progress['captured']==target
 rows=[json.loads(x) for x in (D/'states.jsonl').read_text().splitlines()];assert [x['stop'] for x in rows]==list(range(target))
 expected={f'{i:06d}.png' for i in range(target)};cameras={}
 for role,serial in [('wrist','260322276316'),('fixed','405622076435')]:
  meta=json.loads((D/role/'meta.json').read_text());assert meta['frames']==target and meta['capture_complete']
  assert meta['device']['serial_number']==serial,(phase,role,meta['device'])
  for kind in ['color','depth']:assert {p.name for p in (D/role/kind).glob('*.png')}==expected
  with (D/role/'index.csv').open() as f:index=list(csv.DictReader(f))
  assert len(index)==target and [int(x['frame']) for x in index]==list(range(target))
  cameras[role]={'frames':target,'color_pngs':target,'depth_pngs':target,'serial':serial,'bytes':meta['bytes_written'],'extrinsics_status':meta['extrinsics_status']}
 for row in rows:
  assert row['state_before']['safety_mode']==row['state_after']['safety_mode']==1
  for f in row['files']:
   if f['name']=='sample.json':p=D/'samples'/f"{row['stop']:06d}.json"
   else:
    role,kind=f['name'].removesuffix('.png').split('_');p=D/role/kind/f"{row['stop']:06d}.png"
   assert p.stat().st_size==f['bytes'],('Stored file size mismatch',p)
 assert not list(D.rglob('*.part'))
 result={'status':'passed','views':target,'scan_path':str(D),'cameras':cameras,'state_rows':len(rows),'total_pngs':target*4,'index_and_filenames_complete':True,'all_file_sizes_match_capture_records':True,'transfer_hashes':'verified at each write; no redundant full reread','png_shapes_and_dtypes':'verified at each write','versions':dict(collections.Counter(x.get('execution_version','original_v1') for x in rows)),'target_counts':dict(collections.Counter(x['target'] for x in rows)),'maximum_joint_error_deg':max(x['planned_pose_error']['max_joint_deg'] for x in rows),'maximum_camera_position_error_mm':max(x['planned_pose_error']['camera_translation_mm'] for x in rows),'maximum_camera_rotation_error_deg':max(x['planned_pose_error']['camera_rotation_deg'] for x in rows),'hardware_synchronized':False,'lighting_probe_present':phase=='objects','completed_at_utc':now}
 (ROOT/'reports'/f'{phase}_phase_data_audit.json').write_text(json.dumps(result,indent=2))
 phases[phase]=result
req=urllib.request.Request('http://127.0.0.1:48591/',data=b'{"command":"state"}',headers={'Content-Type':'application/json'})
with urllib.request.urlopen(req,timeout=5) as f:state=json.load(f)
assert state['dashboard']['running']=='Program running: false' and state['state']['safety_mode']==1 and state['state']['robot_mode']==7 and state['state']['rtde_connected']
assert max(map(abs,state['state']['qd_rad_s']))<.003
plan=json.loads((ROOT/'planning/background_300/outputs/camera_scan_plan.json').read_text())
parkerr=float(np.max(abs(np.array(state['state']['q_rad'])-plan['parking_q_rad'])));assert parkerr<.001,parkerr
report={'status':'complete','completed_at_utc':now,'output_root':str(ROOT),'phases':phases,'total_camera_views_per_camera':752,'total_color_pngs':1504,'total_depth_pngs':1504,'total_pngs':3008,'current_policy':json.loads((ROOT/'device_io/motion_policy.json').read_text()),'robot_parked':True,'parking_joint_error_rad':parkerr,'robot_end_state':state,'additional_camera_winding_turns_at_park':0,'fixed_camera_extrinsics':'not calibrated; stored as null','wrist_camera_extrinsics':'existing hand-eye locally verified; measured poses recorded for every view','background_execution_errors':0 if not (ROOT/'reports/device_errors.jsonl').exists() else 'see reports/device_errors.jsonl'}
(ROOT/'collection_summary.json').write_text(json.dumps(report,ensure_ascii=False,indent=2))
status=json.loads((ROOT/'run_status.json').read_text());status.update(status='complete',stage='collection_complete',object_capture_count=452,background_capture_count=300,hardware_motion_commands_sent=state['motion_count'],completed_at_utc=now,final_audit='collection_summary.json');(ROOT/'run_status.json').write_text(json.dumps(status,ensure_ascii=False,indent=2))
hold=json.loads((ROOT/'device_io/execution_hold.json').read_text());hold.update(active=True,reason='All authorized collection phases completed and robot parked; no additional automatic motion',completed_at_utc=now);(ROOT/'device_io/execution_hold.json').write_text(json.dumps(hold,ensure_ascii=False,indent=2))
with (ROOT.parent/'SESSION_NOTES.md').open('a') as f:f.write('\nFULL COLLECTION COMPLETE. Objects452 +background300 viewpoints per camera, total3008 PNGs (wrist/fixed RGB+native depth),752 state rows. Exact indices/names/metadata/frame counts and stored sizes verified; per-write PNG and SHA checks passed. Background run completed without errors in1982.55s, returned parking pose, no added wrist turns, NORMAL/no program running. New full report full_process_test/collection_summary.json. Hardware motion count '+str(state['motion_count'])+'. Execution hold active because task complete; local bridge36248 idle, SSH49295 remains live. Fixed-camera extrinsics uncalibrated/null; wrist measured poses and verified existing hand-eye present. User removed metallic hemisphere for background; actual scene snapshot records it. No downstream reconstruction launched.\n')
print(json.dumps({'status':'complete','views':{'objects':452,'background':300},'total_pngs':3008,'robot_parked':True,'parking_joint_error_rad':parkerr,'motion_count':state['motion_count'],'max_pose_errors':{k:{'joint_deg':v['maximum_joint_error_deg'],'camera_mm':v['maximum_camera_position_error_mm']} for k,v in phases.items()}}))

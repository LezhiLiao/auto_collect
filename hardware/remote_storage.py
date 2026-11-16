"""Ship RAM-buffered files over SSH; remove PNG buffers only after SHA256 ACK."""
import hashlib,io,shlex,subprocess,tarfile
from pathlib import Path
import os,sys
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'scripts'))
from ssh_session import ExistingSSH
REMOTE_PY=os.environ.get('AUTO_COLLECT_REMOTE_PYTHON','python3')
BUNDLE=os.environ.get('AUTO_COLLECT_REMOTE_BUNDLE','')
class RemoteStorage:
 def __init__(self,local,remote):
  self.local=Path(local).resolve();self.remote=remote
  if not self.local.is_relative_to(Path('/dev/shm')):raise ValueError('Capture buffer must be RAM-backed /dev/shm')
  if not remote.startswith('/') or '..' in Path(remote).parts:raise ValueError('Remote destination must be an absolute path without traversal')
  self.ssh=ExistingSSH()
  self.ssh.run('mkdir '+shlex.quote(remote),timeout=20)
 def sync(self,files,remove_png=True):
  files=[Path(p) for p in files if Path(p).is_file()];manifest=[];payload=io.BytesIO()
  with tarfile.open(fileobj=payload,mode='w') as tar:
   for p in files:
    rel=p.relative_to(self.local).as_posix();data=p.read_bytes();manifest.append(hashlib.sha256(data).hexdigest()+'  '+rel+'\n')
    info=tarfile.TarInfo(rel);info.size=len(data);info.mode=0o644;tar.addfile(info,io.BytesIO(data))
   data=''.join(manifest).encode();info=tarfile.TarInfo('.last_batch_sha256');info.size=len(data);info.mode=0o644;tar.addfile(info,io.BytesIO(data))
  command='tar --no-same-owner -xf - -C '+shlex.quote(self.remote)+' && cd '+shlex.quote(self.remote)+' && sha256sum -c .last_batch_sha256'
  result=self.ssh.run(command,input=payload.getvalue(),timeout=90)
  if result.returncode:raise RuntimeError('Remote upload/checksum failed; RAM files retained: '+result.stderr.decode(errors='replace')+result.stdout.decode(errors='replace'))
  if remove_png:
   for p in files:
    if p.suffix.lower()=='.png':p.unlink()
  return len(files)
 def verify(self,count):
  code="import json; from pathlib import Path; from gello.cameras.realsense_recorder import verify_episode; from auto_recons.replay_capture import _verify_scan; p=Path("+repr(self.remote+'/scan')+"); cameras=[verify_episode(p/n) for n in ['wrist','fixed']]; alignment=_verify_scan(p,['wrist','fixed'],"+str(count)+"); assert all(c['ok'] and c['frames']=="+str(count)+" for c in cameras), cameras; print(json.dumps({'camera_verification':cameras,'alignment':alignment}))"
  cmd='PYTHONPATH='+shlex.quote(BUNDLE+':'+BUNDLE+'/gello_software')+' '+shlex.quote(REMOTE_PY)+' -c '+shlex.quote(code)
  if not BUNDLE:raise RuntimeError('Set AUTO_COLLECT_REMOTE_BUNDLE to the existing server recording module bundle')
  result=self.ssh.run(cmd,timeout=90)
  import json
  return json.loads(result.stdout)

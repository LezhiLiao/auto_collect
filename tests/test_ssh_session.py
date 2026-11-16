import sys,unittest,socket,tempfile,subprocess
from pathlib import Path
from unittest.mock import patch
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'scripts'))
from ssh_session import ExistingSSH

class SSHSession(unittest.TestCase):
 def test_missing_socket_never_invokes_ssh(self):
  with tempfile.TemporaryDirectory() as t,patch('ssh_session.subprocess.run') as run:
   with self.assertRaises(RuntimeError):ExistingSSH('user@host',22,Path(t)/'missing').run('true')
   run.assert_not_called()
 def test_dead_master_no_retry_or_remote_command(self):
  with tempfile.TemporaryDirectory() as t:
   p=Path(t)/'socket';s=socket.socket(socket.AF_UNIX);s.bind(str(p))
   try:
    with patch('ssh_session.subprocess.run',return_value=subprocess.CompletedProcess([],1)) as run:
     with self.assertRaises(RuntimeError):ExistingSSH('user@host',22,p).run('true')
     self.assertEqual(run.call_count,1)
   finally:s.close()
 def test_every_channel_disables_new_connection_fallback(self):
  with tempfile.TemporaryDirectory() as t:
   p=Path(t)/'socket';s=socket.socket(socket.AF_UNIX);s.bind(str(p))
   try:
    with patch('ssh_session.subprocess.run',return_value=subprocess.CompletedProcess([],0,b'',b'')) as run:
     ExistingSSH('user@host',22,p).run('printf safe')
     self.assertEqual(run.call_count,2)
     for call in run.call_args_list:
      argv=call.args[0];self.assertIn('ProxyCommand=false',argv);self.assertIn('ControlMaster=no',argv);self.assertIn(str(p),argv)
   finally:s.close()

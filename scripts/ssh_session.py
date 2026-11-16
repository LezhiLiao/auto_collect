"""Use an EXISTING SSH transport only; never establish or reconnect one."""
import argparse
import os
from pathlib import Path
import stat
import subprocess

class ExistingSSH:
    def __init__(self, host=None, port=None, control_path=None):
        self.host = host or os.environ.get('AUTO_COLLECT_SSH_HOST')
        self.port = str(port or os.environ.get('AUTO_COLLECT_SSH_PORT', '22'))
        self.control_path = Path(control_path or os.environ.get('AUTO_COLLECT_SSH_CONTROL_PATH', '/nonexistent/auto_collect_socket'))
        if not self.host or self.host.startswith('-') or any(c.isspace() for c in self.host):
            raise ValueError('Set AUTO_COLLECT_SSH_HOST to user@host')
        if not self.port.isdecimal() or not 1 <= int(self.port) <= 65535:
            raise ValueError('Invalid SSH port')

    def _args(self):
        # ProxyCommand=false makes OpenSSH fallback fail locally if the master
        # disappears between checking its socket and opening a multiplexed channel.
        return ['ssh', '-S', str(self.control_path), '-o', 'ControlMaster=no',
                '-o', 'ProxyCommand=false', '-o', 'BatchMode=yes',
                '-o', 'ConnectionAttempts=1', '-p', self.port]

    def check(self):
        try:
            is_socket = stat.S_ISSOCK(self.control_path.stat().st_mode)
        except FileNotFoundError:
            is_socket = False
        if not is_socket:
            raise RuntimeError('Existing SSH socket unavailable; stopped, no reconnect attempted')
        result = subprocess.run(self._args() + ['-O', 'check', self.host], capture_output=True, timeout=10)
        if result.returncode:
            raise RuntimeError('SSH master unavailable; stop and request user direction before reconnecting')

    def run(self, command, *, input=None, timeout=90):
        self.check()
        return subprocess.run(self._args() + [self.host, command], input=input,
                              capture_output=True, timeout=timeout, check=True)

if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--command', required=True)
    args = parser.parse_args()
    result = ExistingSSH().run(args.command)
    print(result.stdout.decode(errors='replace'), end='')

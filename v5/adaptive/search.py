"""Offline proposal search in the robot base frame. Auditing is separate."""
from pathlib import Path
import json, hashlib
import numpy as np

OUT=Path('adaptive/out')
CFG=Path('adaptive/settings.json')
def read(f):return json.loads(Path(f).read_text())
def digest(f):return hashlib.sha256(Path(f).read_bytes()).hexdigest()
def write(f,d):
    tmp=Path(f).with_suffix('.tmp')
    tmp.write_text(json.dumps(d,allow_nan=False,indent=1,ensure_ascii=False)+'\n')
    tmp.replace(f)

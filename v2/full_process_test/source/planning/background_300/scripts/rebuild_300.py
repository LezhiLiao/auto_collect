from pathlib import Path
import subprocess,sys
p=Path(__file__).resolve().parent
for name in ["select_300.py","optimize_route.py","finalize_current.py","render_background.py"]:
 print("RUN",name,flush=True)
 subprocess.run([sys.executable,str(p/name)],check=True)

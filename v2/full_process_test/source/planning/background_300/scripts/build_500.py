from pathlib import Path
import subprocess,sys
p=Path(__file__).resolve().parent
for name in ["build_route.py","optimize_route.py"]:
 print("RUN",name,flush=True)
 subprocess.run([sys.executable,str(p/name)],check=True)

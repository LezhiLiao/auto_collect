from pathlib import Path
import subprocess,sys
p=Path(__file__).resolve().parent
for n in ["generate_candidates.py","build_route.py","optimize_route.py","finalize_current.py","render_background.py"]:
 print("RUN",n,flush=True)
 subprocess.run([sys.executable,str(p/n)],check=True)

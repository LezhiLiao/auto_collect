from pathlib import Path
import subprocess,sys
p=Path(__file__).resolve().parent
for s in ['generate_candidates.py','build_route.py','optimize_route.py','validate_ik.py','render_background.py','document_results.py']:
 print('RUN',s,flush=True)
 subprocess.run([sys.executable,str(p/s)],check=True)

from pathlib import Path
import subprocess,sys
p=Path(__file__).resolve().parents[1]
for script in ['robot_model.py','generate_candidates.py','build_route.py','optimize_route.py','render_trajectory.py','validate_and_document.py']:
 print('RUN',script,flush=True)
 subprocess.run([sys.executable,str(p/'scripts'/script)],cwd=p,check=True)

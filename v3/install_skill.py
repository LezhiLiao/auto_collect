"""Install the repository-owned skill without adding model assets or credentials."""
import argparse,json,os,shutil
from pathlib import Path
p=argparse.ArgumentParser();p.add_argument('--destination',type=Path);p.add_argument('--replace',action='store_true');a=p.parse_args();root=Path(__file__).resolve().parent;dest=a.destination or Path(os.environ.get('CODEX_HOME',Path.home()/'.codex'))/'skills/collect-real2sim'
if dest.exists():
    if not a.replace:raise SystemExit('Skill exists; inspect it and use --replace only when intended')
    shutil.rmtree(dest)
shutil.copytree(root/'skills/collect-real2sim',dest);(dest/'references/repository.json').write_text(json.dumps({'v3_root':str(root)},indent=2));print(dest)

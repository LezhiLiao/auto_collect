"""Keep visual background but remove the old packaged robot/physics before insertion."""
import json
from pathlib import Path

def install(Environment):
 original=Environment._load_components
 def load(config):
  l=original(config);configure=l.configure_factory_physx_scene
  def clean(stage,debug_path):
   children=[(str(p.GetPath()),str(p.GetTypeName())) for p in stage.GetDefaultPrim().GetChildren()]
   Path(config.recording.output_dir,'source_scene_children.json').write_text(json.dumps(children,indent=2))
   # The background delivery packages its own calibrated robot and collider.
   # Use only its appearance; this environment constructs its own robot/collider.
   for prim in list(stage.GetDefaultPrim().GetChildren()):
    name=prim.GetName().lower()
    if any(s in name for s in ('robot','collision','physics')):stage.RemovePrim(prim.GetPath())
   return configure(stage,debug_path)
  l.configure_factory_physx_scene=clean
  return l
 Environment._load_components=staticmethod(load)

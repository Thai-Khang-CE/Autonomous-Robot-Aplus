import hashlib,json,subprocess,sys
from pathlib import Path
repo=Path.cwd()
paths=set()
for directory in ('ai/src','ai/scripts','ai/tests','src'):
 for path in Path(directory).rglob('*'):
  if path.is_file() and path.suffix in ('.py','.cpp','.hpp','.yaml','.sdf','.xacro','.xml','.txt','.cfg'):
   paths.add(path)
for name in ('run_one.sh','validate.py','freeze.py','qualification.json','batch.py'):
 paths.add(Path('ai/evidence/postfix_shutdown_qualification_guarded')/name)
paths.add(Path('ai/evidence/runtime_latency/resources.py'))
paths.update(Path('install').rglob('libcommand_watchdog.so'))
paths.add(Path('../bridge_diagnostic/install/ros_gz_bridge/lib/libros_gz_bridge.so'))
paths.add(Path('../bridge_diagnostic/install/ros_gz_bridge/lib/ros_gz_bridge/parameter_bridge'))
sha=lambda p:hashlib.sha256(p.read_bytes()).hexdigest()
data=dict(head=subprocess.check_output(['git','rev-parse','HEAD'],text=True).strip(),
          tracked_diff_sha256=hashlib.sha256(subprocess.check_output(['git','diff'])).hexdigest(),
          files={str(p):sha(p) for p in sorted(paths)})
target=Path('ai/evidence/postfix_shutdown_qualification_guarded/frozen_manifest.json')
if '--verify' in sys.argv:
 assert data==json.loads(target.read_text()),'qualification inputs changed'
else:
 with target.open('x') as f:json.dump(data,f,indent=2)
print(sha(target))

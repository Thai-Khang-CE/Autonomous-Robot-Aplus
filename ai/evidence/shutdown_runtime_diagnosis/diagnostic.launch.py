"""Observe public launch lifecycle events around an unchanged included launch file."""
import json,os,pathlib,threading,time
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription,RegisterEventHandler
from launch.event_handlers import OnShutdown,OnProcessStart,OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource

def emit(kind,event):
 record=dict(event=kind,monotonic_ns=time.monotonic_ns(),boot_id=pathlib.Path('/proc/sys/kernel/random/boot_id').read_text().strip(),pid=os.getpid(),tid=threading.get_native_id())
 for name in ('pid','process_name','returncode','reason','due_to_sigint'):
  if hasattr(event,name):record['child_'+name if name=='pid' else name]=getattr(event,name)
 with pathlib.Path(os.environ['LAUNCH_EVENT_TRACE']).open('a',encoding='utf-8') as file:
  file.write(json.dumps(record)+'\n');file.flush();os.fsync(file.fileno())
 return []

def generate_launch_description():
 return LaunchDescription([
  RegisterEventHandler(OnShutdown(on_shutdown=lambda event,context:emit('shutdown_requested',event))),
  RegisterEventHandler(OnProcessStart(on_start=lambda event,context:emit('process_started',event))),
  RegisterEventHandler(OnProcessExit(on_exit=lambda event,context:emit('process_exited',event))),
  IncludeLaunchDescription(PythonLaunchDescriptionSource(os.environ['DIAGNOSTIC_LAUNCH_SOURCE']),launch_arguments=json.loads(os.environ.get('DIAGNOSTIC_LAUNCH_ARGS','{}')).items()),
 ])

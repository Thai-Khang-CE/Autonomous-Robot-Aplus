from pathlib import Path
import json,os,time
from gz.transport13 import Node
from gz.msgs10.stringmsg_pb2 import StringMsg
base=Path(__file__).resolve().parent
identity=json.loads((base/'sacfull_01.server_identity_snapshot.json').read_text())
os.environ['GZ_PARTITION']=identity['GZ_PARTITION']
rows=[]
node=Node()
def callback(message):rows.append({'clock':'CLOCK_MONOTONIC','monotonic_ns':time.monotonic_ns(),'boot_id':Path('/proc/sys/kernel/random/boot_id').read_text().strip(),'data':message.data})
assert node.subscribe(StringMsg,'/model/robot_aplus/command_watchdog/status',callback)
end=time.monotonic()+1.
while time.monotonic()<end:time.sleep(.02)
node.unsubscribe('/model/robot_aplus/command_watchdog/status')
with (base/'sacfull_01.readonly_native_status_snapshot.json').open('x') as f:json.dump(rows,f,indent=2)
print(rows[-1] if rows else 'no current status observed')

import json,time
from threading import Condition
from wait_scope import NativeWaitProbe
probe=NativeWaitProbe(); condition=Condition()
with condition:
 probe.begin();start=time.monotonic_ns();condition.wait(.04);elapsed=time.monotonic_ns()-start;probe.end()
r={'elapsed_ns':elapsed,'samples':probe.samples(),'dropped':probe.dropped(),'clock':'CLOCK_MONOTONIC'}
assert r['samples'] and any(x['module'].endswith('python3') or 'python' in x['module'] for x in r['samples'])
assert any(x['elapsed_ns']>30000000 for x in r['samples']);assert not r['dropped']
print(json.dumps(r,indent=2))

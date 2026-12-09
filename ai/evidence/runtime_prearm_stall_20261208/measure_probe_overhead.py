import json,time,statistics
from wait_scope import NativeWaitProbe
probe=NativeWaitProbe()
def summarize(values):
 v=sorted(values)
 return {'n':len(v),'median_ns':statistics.median(v),'p95_ns':v[int(len(v)*.95)],'max_ns':max(v)}
control=[];expanded=[]
for _ in range(20000):
 start=time.perf_counter_ns();finish=time.perf_counter_ns();control.append(finish-start)
 start=time.perf_counter_ns();probe.begin();probe.end();finish=time.perf_counter_ns();expanded.append(finish-start)
print(json.dumps({'clock':'CLOCK_MONOTONIC','scope_empty_control':summarize(control),'scope_empty_native':summarize(expanded),'limitations':'microbenchmark only; excludes event serialization, dladdr and process scheduling under simulation'},indent=2))

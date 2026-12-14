import pathlib,json,struct,sys,statistics
p=pathlib.Path(sys.argv[1])
S=[json.loads(x) for x in (p/'supervisor.jsonl').read_text().splitlines()]
G=[json.loads(x) for x in (p/'watchdog.jsonl').read_text().splitlines()]
B=[r for r in struct.iter_unpack('=5Q',next(p.glob('bridge-*.bin')).read_bytes()) if r[0]]
assert len({r['boot_id'] for r in S+G})==1
assert [r[0] for r in B]==list(range(1,len(B)+1))
calls={r['sequence']:r for r in S if r['event']=='cmd_vel_publish_call'}
returns={r['sequence']:r for r in S if r['event']=='cmd_vel_publish_return'}
pairs=[]
for n,c in calls.items():
 if n not in returns: continue
 r=returns[n]; assert c['tid']==r['tid']
 pairs.append(dict(seq=n,tid=c['tid'],wall_ms=(r['monotonic_ns']-c['monotonic_ns'])/1e6,cpu_ms=(r['thread_cpu_ns']-c['thread_cpu_ns'])/1e6))
bc=[]
for i,r in enumerate(B):
 if r[3]!=3: continue
 x=B[i:i+6]; assert [v[3] for v in x]==[3,4,5,6,7,8]
 assert len({v[2] for v in x})==1
 bc.append(dict(tid=r[2],wall_ms=(x[-1][1]-r[1])/1e6,cpu_ms=(x[-1][4]-r[4])/1e6))
def summary(rows):
 return dict(count=len(rows),wall_median_ms=statistics.median(r['wall_ms'] for r in rows),wall_max_ms=max(r['wall_ms'] for r in rows),slowest=sorted(rows,key=lambda r:r['wall_ms'],reverse=True)[:5])
print(json.dumps(dict(supervisor_publish=summary(pairs),bridge_callback=summary(bc),bridge_entry_gap_ms=max(b-a for a,b in zip([x[1] for x in B if x[3]==3],[x[1] for x in B if x[3]==3][1:]))/1e6,
watchdog_expired=[r for r in G if r['event']=='watchdog_expired'],max_age_ms=max(r['command_age_ms'] for r in G if r['event']=='command_receive'),
unreturned=len(calls.keys()-returns.keys()),nonzero=sum(r['linear_x']!=0 or r['angular_z']!=0 for r in calls.values())),indent=2))

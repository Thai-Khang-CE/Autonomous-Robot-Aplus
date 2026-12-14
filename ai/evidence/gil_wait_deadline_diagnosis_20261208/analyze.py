import json,re,csv,hashlib,sys
from pathlib import Path
b=Path(__file__).resolve().parent;label=sys.argv[1];d=b/(label+'_capture');run=b/label
m=json.loads((d/'mapping.json').read_text());target=m['kernel_tid']
text=(d/'scheduler.trace').read_text();assert 'LOST EVENTS' not in text
stats=(d/'per_cpu_stats.txt').read_text()
for line in stats.splitlines():
 if line.startswith(('overrun:','dropped events:','commit overrun:')):assert int(line.split(':')[1])==0,line
pattern=re.compile(r'\s(\d+\.\d+): (sched_switch|sched_wakeup|sched_wakeup_new): (.*)')
events=[]
for line in text.splitlines():
 p=pattern.search(line)
 if p:events.append((round(float(p[1])*1e9),p[2],p[3],line))
events.sort(key=lambda x:x[0])
segments=[];pending=None
for stamp,event,fields,line in events:
 if event=='sched_switch':
  prev=int(re.search(r'prev_pid=(\d+)',fields)[1]);nxt=int(re.search(r'next_pid=(\d+)',fields)[1])
  if nxt==target and pending is not None:
   end=stamp;start=pending['start_ns'];wake=pending.get('wakeup_ns')
   if end>=start:
    if pending['state'].startswith('R'):blocked=0;runnable=end-start
    elif wake is not None and start<=wake<=end:blocked=wake-start;runnable=end-wake
    else:blocked=None;runnable=None
    segments.append({**pending,'end_ns':end,'offcpu_ms':(end-start)/1e6,'blocked_ms':None if blocked is None else blocked/1e6,'runnable_ms':None if runnable is None else runnable/1e6})
   pending=None
  if prev==target:
   state=re.search(r'prev_state=(\S+)',fields)[1];pending={'start_ns':stamp,'state':state,'switch_out':line}
 else:
  tid=int(re.search(r'pid=(\d+)',fields)[1])
  if tid==target and pending is not None and 'wakeup_ns' not in pending:pending['wakeup_ns']=stamp
trace=[json.loads(x) for x in (run/'supervisor.jsonl').read_text().splitlines()]
map_event,=[x for x in trace if x['event']=='diagnostic_scheduler_mapping']
assert map_event['local_tid']==m['local_tid']==m['local_pid']==map_event['local_pid']
marker_ts=round(float(re.search(r'\s(\d+\.\d+): tracing_mark_write:',m['trace_line'])[1])*1e9)
assert abs(marker_ts-m['marker_ns'])<10000000
pubs=[x for x in trace if x['event']=='cmd_vel_publish_return'];gaps=[]
for a,z in zip(pubs,pubs[1:]):
 lo,hi=a['publish_finished_ns'],z['publish_started_ns']
 if hi-lo<60000000:continue
 relevant=[x for x in segments if x['start_ns']<hi and x['end_ns']>lo]
 offcpu=sum(max(0,min(x['end_ns'],hi)-max(x['start_ns'],lo)) for x in relevant)/1e6
 gaps.append({'previous_sequence':a['sequence'],'next_sequence':z['sequence'],'start_ns':lo,'end_ns':hi,'gap_ms':(hi-lo)/1e6,'overlapping_offcpu_ms':offcpu,'segments':relevant})
waits=[x for x in trace if x['event']=='diagnostic_native_waits'];gz=[json.loads(x) for x in (run/'watchdog.jsonl').read_text().splitlines()]
with (run/'final_commands.csv').open() as f:commands=list(csv.DictReader(f))
assert all(float(x['linear_x'])==float(x['angular_z'])==0 for x in commands)
assert not any(x['event']=='arm_transition' for x in trace)
assert all(x['dropped']==0 for x in waits)
result={'clock':'CLOCK_MONOTONIC','boot_id':m['boot_id'],'kernel_tid':target,'local_tid':m['local_tid'],'marker_alignment_difference_ns':marker_ts-m['marker_ns'],'scheduler_events':len(events),'offcpu_segments':len(segments),'max_offcpu_ms':max(x['offcpu_ms'] for x in segments),'max_known_runqueue_ms':max((x['runnable_ms'] for x in segments if x['runnable_ms'] is not None),default=0),'max_known_blocked_ms':max((x['blocked_ms'] for x in segments if x['blocked_ms'] is not None),default=0),'max_publish_ms':max((x['publish_finished_ns']-x['publish_started_ns'])/1e6 for x in pubs),'max_publish_gap_ms':max((z['publish_started_ns']-a['publish_finished_ns'])/1e6 for a,z in zip(pubs,pubs[1:])),'max_native_scope_ms':max((x['end_ns']-x['start_ns'])/1e6 for x in waits),'max_native_wait_ms':max((z['elapsed_ns']/1e6 for x in waits for z in x['waits']),default=0),'watchdog_expirations':[x for x in gz if x['event']=='watchdog_expired'],'max_receive_age_ms':max(x['command_age_ms'] for x in gz if x['event']=='command_receive'),'zero_final_rows':len(commands),'arm_attempts':0,'tracing_overruns':0,'note':'scheduler measurement from this run only; no retrospective attribution of historical failure'}
with (d/'analysis.json').open('x') as f:json.dump(result,f,indent=2)
with (d/'publish_gap_segments.json').open('x') as f:json.dump(gaps,f,indent=2)
with (d/'offcpu_segments.csv').open('x',newline='') as f:
 keys=['start_ns','end_ns','state','wakeup_ns','offcpu_ms','blocked_ms','runnable_ms'];writer=csv.DictWriter(f,fieldnames=keys,extrasaction='ignore');writer.writeheader();writer.writerows(segments)
print(json.dumps(result,indent=2))

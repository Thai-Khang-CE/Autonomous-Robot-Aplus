import csv, json, collections
from pathlib import Path
root=Path('ai/evidence/stage_c_c1_20261209_01/open_validation_prearm_03')
out=Path('ai/evidence/stage_c_c1_20261209_01/prearm03_audit/direct_zero_only_audit_v2.json')
r=json.loads((root/'result.json').read_text())
assert r['result']=='PASS' and r['prearm_only'] is True
assert r['supervisor_armed'] is False and r['downstream_armed'] is False
assert r['watchdog_state']=='zero_only' and r['watchdog_wheel_targets_zero'] is True
with (root/'policy_candidates.csv').open(newline='') as f: candidates=list(csv.DictReader(f))
assert candidates
candidate_nonzero=[x for x in candidates if float(x['linear_x'])!=0 or float(x['angular_z'])!=0]
supervisor=[]
for line in (root/'supervisor.jsonl').read_text().splitlines():
 try: supervisor.append(json.loads(line))
 except json.JSONDecodeError: raise AssertionError('invalid supervisor JSONL line')
finals=[x for x in supervisor if x.get('event')=='cmd_vel_publish_call']
assert finals
final_nonzero=[x for x in finals if float(x['linear_x'])!=0 or float(x['angular_z'])!=0]
assert not candidate_nonzero and not final_nonzero
assert r['nonzero_candidate_count']==0 and r['nonzero_final_command_count']==0
watchdog=[]
for line in (root/'watchdog.jsonl').read_text().splitlines():
 try: watchdog.append(json.loads(line))
 except json.JSONDecodeError: raise AssertionError('invalid watchdog JSONL line')
counts=collections.Counter(x.get('event') for x in watchdog)
receives=[x for x in watchdog if x.get('event')=='command_receive']
refreshes=[x for x in watchdog if x.get('event')=='lease_refresh']
expirations=[x for x in watchdog if 'expir' in str(x.get('event','')).lower()]
assert receives and len(receives)==len(refreshes) and not expirations
assert all(x.get('epoch')==0 and x.get('boot_id')==r['source_identity']['boot_id'] for x in receives+refreshes)
summary={
 'result':'PASS','source_run':str(root),'scenario_id':r['scenario_id'],
 'prearm_only':True,'supervisor_armed':False,'downstream_armed':False,
 'candidate_rows':len(candidates),'candidate_nonzero_rows':len(candidate_nonzero),
 'supervisor_publish_calls':len(finals),'supervisor_final_nonzero_rows':len(final_nonzero),
 'watchdog_event_counts':dict(counts),'receive_count':len(receives),'lease_refresh_count':len(refreshes),
 'watchdog_expirations':len(expirations),'watchdog_final_state':r['watchdog_state'],
 'wheel_targets_zero':r['watchdog_wheel_targets_zero'],'boot_id':r['source_identity']['boot_id'],
 'epoch':0,'source_identity':r['source_identity'],
}
out.write_text(json.dumps(summary,indent=2)+'\n')
print(json.dumps(summary,indent=2))

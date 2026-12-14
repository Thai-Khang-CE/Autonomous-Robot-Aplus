import csv, json, math
from pathlib import Path
root=Path('ai/evidence/stage_c_c1_20261209_01/open_validation_prearm_03')
out=Path('ai/evidence/stage_c_c1_20261209_01/prearm03_audit/direct_zero_only_audit.json')
r=json.loads((root/'result.json').read_text())
assert r['result']=='PASS' and r['prearm_only'] is True
assert r['supervisor_armed'] is False and r['downstream_armed'] is False
assert r['watchdog_state']=='zero_only' and r['watchdog_wheel_targets_zero'] is True
with (root/'policy_candidates.csv').open(newline='') as f:
    candidates=list(csv.DictReader(f))
with (root/'nav2_commands.csv').open(newline='') as f:
    finals=list(csv.DictReader(f))
assert candidates and finals
nonzero_candidates=[]
for row in candidates:
    lin=float(row.get('linear_x',row.get('linear_mps',0.0)))
    ang=float(row.get('angular_z',row.get('angular_radps',0.0)))
    if lin!=0 or ang!=0: nonzero_candidates.append(row)
nonzero_finals=[]
for row in finals:
    lin=float(row.get('linear_x',row.get('linear_mps',0.0)))
    ang=float(row.get('angular_z',row.get('angular_radps',0.0)))
    if lin!=0 or ang!=0: nonzero_finals.append(row)
assert not nonzero_candidates and not nonzero_finals
assert r['nonzero_candidate_count']==0 and r['nonzero_final_command_count']==0
summary={
 'result':'PASS','source_run':str(root),'scenario_id':r['scenario_id'],
 'prearm_only':True,'supervisor_armed':False,'downstream_armed':False,
 'candidate_rows':len(candidates),'candidate_nonzero_rows':len(nonzero_candidates),
 'final_command_rows':len(finals),'final_nonzero_rows':len(nonzero_finals),
 'watchdog_state':r['watchdog_state'],'wheel_targets_zero':r['watchdog_wheel_targets_zero'],
 'source_identity':r['source_identity'],
}
out.write_text(json.dumps(summary,indent=2)+'\n')
print(json.dumps(summary,indent=2))

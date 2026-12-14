from pathlib import Path
import json,os,subprocess,sys,time
ROOT=Path('/home/nvviet05/robot_aplus_ws/repo');BASE=ROOT/'ai/evidence/sustained_sensor_health_20261208'
mode=sys.argv[1];assert mode in ('snapshot_fixed_1ms20hz','candidate_2ms20hz')
sys.path.insert(0,str(ROOT/'ai/scripts'))
import verify_stage_c_navigation_prearm as fixture
fixture.OBSERVE_S=120.0
out=BASE/mode;assert not out.exists()
metadata={'profile':mode,'runtime_override':{'OBSERVE_S':120.0},'duration_applies_only_to':'zero-only observation; pulse, navigation, safety thresholds unchanged','manifest':'ai/configs/stage_c/scenario_manifest.runtime_v4.yaml','no_policy_worker':True,'no_nonzero_candidate':True,'native_statistics_and_resources':True}
with (BASE/(mode+'.configuration.json')).open('x') as f:json.dump(metadata,f,indent=2)
collector_env=os.environ.copy();collector_env['GZ_PARTITION']=f'robot_aplus_stage_c_prearm_{os.getpid()}'
stop=BASE/(mode+'.collector.stop')
collector=subprocess.Popen([sys.executable,str(BASE/'collect_health.py'),str(out),str(BASE/(mode+'.health.jsonl')),str(stop)],env=collector_env)
try:
 manifest=(BASE/'physics2ms_candidate_manifest.yaml' if mode=='candidate_2ms20hz' else ROOT/metadata['manifest'])
 scenario=('open-validation-00-00-physics2ms-candidate' if mode=='candidate_2ms20hz' else 'open-validation-00-00')
 r=fixture.run(manifest,scenario,out,
    benchmark_navigation=True,exercise_external_abort_guard=True,
    qualification_scan_hz=20,policy_max_linear_mps=.07,policy_max_angular_radps=.15)
 assert r['result']=='PASS' and r['nonzero_final_command_count']==0
 print(json.dumps({'result':'PASS','profile':mode,'output':str(out)}),flush=True)
finally:
 stop.write_text('collector stop after fixture completion')
 collector.wait(timeout=5.)
 assert collector.returncode==0

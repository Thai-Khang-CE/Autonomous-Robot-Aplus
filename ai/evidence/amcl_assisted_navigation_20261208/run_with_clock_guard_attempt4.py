from pathlib import Path
import json, os, selectors, subprocess, sys, threading, time
ROOT=Path('/home/nvviet05/robot_aplus_ws/repo')
BASE=ROOT/'ai/evidence/amcl_assisted_navigation_20261208'
sys.path.insert(0,str(ROOT/'ai/evidence/wsl_clock_rate_recovery_20261208'))
from clock_profile_contract import estimated_rate_ppm, rate_profile_is_valid
mode=sys.argv[1]
assert mode in ('moving_stop','sac08','ppo08','sac5','ppo5','sac45','ppo45','sacfull','ppofull')
run_name=mode+'_04'
stop=threading.Event();errors=[];ready=threading.Event();records=[]
boot=Path('/proc/sys/kernel/random/boot_id').read_text().strip()
logpath=BASE/(run_name+'.continuous_clock.jsonl')

def monitor():
    probe=None
    try:
        with logpath.open('x') as output:
            probe=subprocess.Popen(['/home/nvviet05/robot_aplus_ws/audit_sandbox/aplus_clock_probe'],stdin=subprocess.PIPE,stdout=subprocess.PIPE,stderr=subprocess.PIPE,text=True,bufsize=1)
            selector=selectors.DefaultSelector();selector.register(probe.stdout,selectors.EVENT_READ)
            if not selector.select(timeout=2.):raise RuntimeError('clock probe ready timeout')
            assert json.loads(probe.stdout.readline())['ready']
            while not stop.is_set():
                probe.stdin.write('sample\n');probe.stdin.flush()
                if not selector.select(timeout=.25):raise RuntimeError('clock probe sample timeout')
                sample=json.loads(probe.stdout.readline())
                record={'event':'clock_profile','clock':'CLOCK_MONOTONIC','monotonic_ns':time.monotonic_ns(),'raw_ns':time.clock_gettime_ns(time.CLOCK_MONOTONIC_RAW),'boot_id':boot,'pid':os.getpid(),'sample':sample,'estimated_rate_ppm':estimated_rate_ppm(sample),'valid':rate_profile_is_valid(sample)}
                output.write(json.dumps(record)+'\n');output.flush();records.append(record)
                if not record['valid']:
                    raise RuntimeError('clock adjustment profile exceeded unchanged 1000 ppm screen')
                ready.set()
                stop.wait(.2)
            selector.close()
    except BaseException as exc:
        errors.append(repr(exc));ready.set()
        trigger=BASE/run_name/'independent_abort.trigger.json'
        event={'event_id':'clock-profile-failure-'+str(os.getpid()),'reason':'continuous_clock_profile_guard','clock':'CLOCK_MONOTONIC','boot_id':boot,'pid':os.getpid(),'monotonic_ns':time.monotonic_ns(),'error':repr(exc)}
        with (BASE/(run_name+'.clock_failure.json')).open('x') as f:json.dump(event,f,indent=2)
        # If startup has not created the independent abort directory yet, fail the
        # driver before motion. During an active run, the existing guard consumes it.
        deadline=time.clock_gettime(time.CLOCK_MONOTONIC_RAW)+2.
        while not trigger.parent.exists() and time.clock_gettime(time.CLOCK_MONOTONIC_RAW)<deadline and not stop.is_set():time.sleep(.01)
        if trigger.parent.exists() and not trigger.exists():
            temporary=trigger.with_name(trigger.name+'.clock_guard.tmp')
            with temporary.open('x') as f:json.dump(event,f);f.flush()
            if not trigger.exists():os.replace(temporary,trigger)
    finally:
        if probe is not None:
            try:
                probe.stdin.write('quit\n');probe.stdin.flush();probe.wait(timeout=2.)
            except (BrokenPipeError,subprocess.TimeoutExpired):
                if probe.poll() is None:probe.terminate();probe.wait(timeout=2.)

thread=threading.Thread(target=monitor);thread.start()
if not ready.wait(timeout=3.):errors.append('clock monitor initialization timeout')
rc=1
try:
    if not errors:
        rc=subprocess.run(['bash',str(BASE/'launch_one_attempt4.sh'),mode],cwd=ROOT).returncode
finally:
    stop.set();thread.join(timeout=3.)
if thread.is_alive():errors.append('clock monitor did not stop')
summary={'result':'PASS' if rc==0 and not errors else 'FAIL','runtime_wrapper_exit_code':rc,'errors':errors,'sample_count':len(records),'boot_id':boot,'minimum_estimated_rate_ppm':min((r['estimated_rate_ppm'] for r in records),default=None),'maximum_estimated_rate_ppm':max((r['estimated_rate_ppm'] for r in records),default=None),'clock_screen_ppm_unchanged':1000}
with (BASE/(run_name+'.clock_guard_summary.json')).open('x') as f:json.dump(summary,f,indent=2)
print(json.dumps(summary,indent=2),flush=True)
sys.exit(0 if summary['result']=='PASS' else 1)

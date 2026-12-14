import subprocess,json,sys,time
from clock_profile_contract import rate_profile_is_valid,estimated_rate_ppm
from pathlib import Path
b=Path(__file__).resolve().parent;name=sys.argv[1]
x=subprocess.run(['/home/nvviet05/robot_aplus_ws/audit_sandbox/aplus_clock_probe'],input='sample\nquit\n',capture_output=True,text=True,check=True);lines=x.stdout.splitlines();s=json.loads(lines[-1])
service=subprocess.run(['systemctl','is-active','systemd-timesyncd'],capture_output=True,text=True)
result={'sample':s,'monotonic_ns':time.monotonic_ns(),'boot_id':Path('/proc/sys/kernel/random/boot_id').read_text().strip(),'clocksource':Path('/sys/devices/system/clocksource/clocksource0/current_clocksource').read_text().strip(),'systemd_timesyncd':service.stdout.strip(),'systemctl_exit':service.returncode,'estimated_rate_ppm':estimated_rate_ppm(s),'rate_screen_ppm':1000}
with (b/(name+'.clock_profile.json')).open('x') as f:json.dump(result,f,indent=2)
assert result['systemd_timesyncd']=='inactive' and rate_profile_is_valid(s)
assert result['boot_id']==json.loads((b/'calibrated_environment_epoch.json').read_text())['boot_id']
print(json.dumps(result))

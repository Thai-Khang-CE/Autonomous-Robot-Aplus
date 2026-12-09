import json, os, subprocess, sys, time
from pathlib import Path
script, target = map(Path,sys.argv[1:])
names={'gz', 'bridge', 'controller_serv', 'planner_server', 'amcl', 'bt_navigator',
       'collision_monit', 'velocity_smooth', 'parameter_bridg'}
with target.with_suffix('.console.log').open('x') as console, target.with_suffix('.resources.jsonl').open('x') as log:
    p=subprocess.Popen(['bash',str(script),str(target)],stdout=console,stderr=subprocess.STDOUT)
    boot=Path('/proc/sys/kernel/random/boot_id').read_text().strip()
    while p.poll() is None:
        rows=[]
        watchdog_pid = None
        status = target / "watchdog_lifecycle.jsonl"
        if status.exists():
            try:
                with status.open() as f:
                    watchdog_pid = str(json.loads(f.readline())['pid'])
            except (OSError, ValueError, KeyError):
                pass
        for pid in Path('/proc').iterdir():
            if not pid.name.isdecimal():
                continue
            try:
                raw=(pid/'stat').read_text()
                i=raw.rindex(')')
                name=raw[raw.index('(')+1:i]
                if pid.name != watchdog_pid and name not in names and not name.startswith('gz sim'):
                    continue
                fields=raw[i+2:].split()
                rows.append({'pid':int(pid.name),'comm':name,'state':fields[0],'utime':int(fields[11]),
                             'stime':int(fields[12]),'threads':int(fields[17]),'start_ticks':int(fields[19]),
                             'rss_pages':int(fields[21]),'schedstat':(pid/'schedstat').read_text().strip()})
            except (OSError, ValueError, IndexError):
                continue
        log.write(json.dumps({'monotonic_ns':time.monotonic_ns(),'boot':boot,'cpu':Path('/proc/stat').read_text().splitlines()[0],
                              'pressure':{k:Path('/proc/pressure',k).read_text().splitlines() for k in ('cpu','memory','io')},
                              'lp_threads':os.environ.get('LP_NUM_THREADS'),'processes':rows})+'\n')
        log.flush()
        time.sleep(0.5)
    rc=p.wait()
target.with_suffix('.exit_code.txt').write_text(str(rc)+'\n')
raise SystemExit(rc)

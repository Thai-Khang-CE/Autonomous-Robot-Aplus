from pathlib import Path
import os,sys,subprocess,threading,json
from robot_aplus_rl.nav2_runtime_dependencies import verify_stage_c_nav2_runtime
import verify_stage_c_navigation_prearm as verifier
print(verify_stage_c_nav2_runtime(Path("ai/configs/stage_c/nav2_runtime_requirements.yaml")),flush=True)
verifier.OBSERVE_S=15.
output=Path(sys.argv[sys.argv.index("--output")+1]).resolve()
done=threading.Event();collector=None;collector_log=None;collection_error=None
def collect():
    global collector,collector_log,collection_error
    try:
        while not done.is_set():
            if ((output/"loaded_plugin_identity.json").exists()
                and os.environ.get("GZ_PARTITION","").startswith("robot_aplus_stage_c_prearm_")):
                collector_log=(output/"native_health_collector.log").open("x")
                collector=subprocess.Popen([sys.executable,
                    "ai/evidence/terminal_command_drain_20261209/collect_native_health_extended.py",
                    str(output),str(output/"native_health.jsonl"),str(output/"native_health.stop")],
                    stdout=collector_log,stderr=subprocess.STDOUT)
                return
            done.wait(.05)
    except Exception as e:collection_error=repr(e)
thread=threading.Thread(target=collect,daemon=True);thread.start()
try:
    code=verifier.main()
finally:
    done.set();thread.join(timeout=2)
    if collector is not None:
        (output/"native_health.stop").touch(exist_ok=False)
        try:collector.wait(timeout=4)
        except subprocess.TimeoutExpired:
            collector.send_signal(2);collector.wait(timeout=3)
        collector_log.close()
    if output.exists():
        with (output/"native_resource_collection.json").open("x") as f:
            json.dump(dict(started=collector is not None,
                returncode=collector.returncode if collector else None,
                collector_error=collection_error,
                intent="read-only resource observer; no command/arm operations",
                reused_source="ai/evidence/sustained_sensor_health_20261208/collect_health.py",
                only_collector_change="bounded620s duration instead240s"),f,indent=2)
raise SystemExit(code)

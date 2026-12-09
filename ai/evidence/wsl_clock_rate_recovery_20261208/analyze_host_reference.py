import json,sys,statistics
from pathlib import Path
b=Path(__file__).resolve().parent;phase=sys.argv[1]
r=[json.loads(x) for x in (b/(phase+'.host.jsonl')).read_text().splitlines()]
fq=r[0]['qpc_frequency']
def qpc(x,side):return x['qpc_'+side+'_ticks']/fq
mid=lambda x:(qpc(x,'before')+qpc(x,'after'))/2
windows=[]
for start in range(0,len(r)-10,10):
 a,z=r[start],r[min(start+10,len(r)-1)];host=mid(z)-mid(a)
 windows.append({'start_index':a['index'],'end_index':z['index'],'host_s':host,'mono_s':(z['guest']['monotonic_ns']-a['guest']['monotonic_ns'])/1e9,'raw_s':(z['guest']['raw_ns']-a['guest']['raw_ns'])/1e9,'mono_rate_error_ppm':(((z['guest']['monotonic_ns']-a['guest']['monotonic_ns'])/1e9)/host-1)*1e6})
a,z=r[0],r[-1];duration=mid(z)-mid(a);host_min=qpc(z,'before')-qpc(a,'after');host_max=qpc(z,'after')-qpc(a,'before');mono=(z['guest']['monotonic_ns']-a['guest']['monotonic_ns'])/1e9;raw=(z['guest']['raw_ns']-a['guest']['raw_ns'])/1e9
out={'phase':phase,'samples':len(r),'host_qpc_s':duration,'host_interval_bounds_s':[host_min,host_max],'monotonic_s':mono,'raw_s':raw,'mono_rate_error_ppm':(mono/duration-1)*1e6,'raw_rate_error_ppm':(raw/duration-1)*1e6,'mono_rate_bounds':[mono/host_max,mono/host_min],'tick_values':sorted({x['guest']['tick_us'] for x in r}),'max_rtt_ms':max((qpc(x,'after')-qpc(x,'before'))*1000 for x in r),'median_rtt_ms':statistics.median((qpc(x,'after')-qpc(x,'before'))*1000 for x in r),'realtime_host_offset_ms':[r[0]['guest']['realtime_ns']/1e6-r[0]['host_utc_ms'],r[-1]['guest']['realtime_ns']/1e6-r[-1]['host_utc_ms']],'windows':windows,'no_cross_clock_origin_subtraction':True}
path=b/(phase+'.analysis.json')
with path.open('x') as f:json.dump(out,f,indent=2)
print(json.dumps(out,indent=2))

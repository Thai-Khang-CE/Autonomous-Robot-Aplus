from pathlib import Path
import copy, hashlib, json, math, subprocess, sys, xml.etree.ElementTree as ET
import yaml
import xacro
ROOT = Path('/home/nvviet05/robot_aplus_ws/repo')
BASE = ROOT / 'ai/evidence/stage_c_runtime_freeze_20261208'
sys.path.insert(0, str(ROOT / 'ai/scripts'))
import generate_stage_c_scenarios as generator
old_path = ROOT / 'ai/configs/stage_c/scenario_manifest.unique_v3.yaml'
new_path = ROOT / 'ai/configs/stage_c/scenario_manifest.runtime_v4.yaml'
contract_path = ROOT / 'ai/configs/stage_c/runtime_contract.v4.yaml'
protocol_path = ROOT / 'ai/configs/stage_c/experiment_protocol.yaml'
assert not new_path.exists() and not contract_path.exists()
sha = lambda b: hashlib.sha256(b).hexdigest()
old_bytes = old_path.read_bytes()
old = yaml.safe_load(old_bytes)
protocol_bytes = protocol_path.read_bytes()
(BASE/'experiment_protocol.before.yaml').write_bytes(protocol_bytes)
(BASE/'git_status_before.txt').write_text(subprocess.check_output(['git','status','--short'],cwd=ROOT,text=True))
source_paths = [ROOT/'src/robot_aplus_description/urdf/mobile_robot.urdf.xacro', ROOT/'src/robot_aplus_simulation/urdf/simulation.urdf.xacro']
source_hash = sha(b''.join(x.read_bytes() for x in source_paths))
model = xacro.process_file(str(source_paths[1]), mappings={
 'motion_qualification':'false','navigation_qualification':'false','benchmark_navigation':'true',
 'qualification_scan_rate':'true','qualification_scan_hz':'20',
}).toxml()
(BASE/'qualified_robot.urdf').write_text(model,encoding='utf-8')
robot = ET.fromstring(model)
physical = ET.Element('physical_model')
for element in robot:
 if element.tag == 'joint': physical.append(copy.deepcopy(element))
 elif element.tag == 'link':
  link = ET.SubElement(physical,'link',element.attrib)
  for child in element:
   if child.tag in ('inertial','collision'): link.append(copy.deepcopy(child))
physical_xml = ET.canonicalize(ET.tostring(physical,encoding='unicode'),strip_text=True)
(BASE/'physical_model.canonical.xml').write_text(physical_xml,encoding='utf-8')
# The body collision is the maximum planar extent of the present primitive model.
lower = next(l for l in robot.findall('link') if l.get('name') == 'lower_deck_link') if any(l.get('name')=='lower_deck_link' for l in robot.findall('link')) else None
if lower is None:
 print('links', [l.get('name') for l in robot.findall('link')])
 raise RuntimeError('inspect actual lower-deck link before deriving footprint')
size = [float(v) for v in lower.find('collision/geometry/box').get('size').split()]
actual_radius = math.hypot(size[0]/2,size[1]/2)
radius = math.ceil(actual_radius*1000)/1000
assert radius == .209
# Conservative radius changes planning metadata only, not the physical robot or starts/goals.
generator.ROBOT_RADIUS_M = radius
world_cache = {}
route_rows=[]
new=copy.deepcopy(old)
for row in new['scenarios']:
 world = ROOT/'src/robot_aplus_simulation'/row['world_file']
 if row['world_file'] not in world_cache:
  assert sha(world.read_bytes()) == row['world_sha256']
  world_cache[row['world_file']] = generator._boxes(ET.fromstring(world.read_bytes()))
 boxes = world_cache[row['world_file']]
 start=(row['start_pose']['x'],row['start_pose']['y']); goal=(row['goal_pose']['x'],row['goal_pose']['y'])
 assert generator._configuration_free(*start,boxes) and generator._configuration_free(*goal,boxes),row['scenario_id']
 length=generator._route(start,goal,boxes)
 assert length is not None,row['scenario_id']
 route_rows.append({'scenario_id':row['scenario_id'],'old_grid_reference_m':row['feasible_reference_path_m'],'new_grid_reference_m':round(length,3),'result':'PASS'})
 row['robot_geometry_sha256']=source_hash
 row['physical_model_sha256']=sha(physical_xml.encode())
 row['feasible_reference_path_m']=round(length,3)
 row['path_reference_method']='8-connected Dijkstra, 0.10 m grid, no diagonal corner cutting, circular radius 0.209 m plus 0.05 m margin; grid reference, not exact continuous shortest path'
for row in new['layouts']:
 row['robot_geometry_sha256']=source_hash
 row['physical_model_sha256']=sha(physical_xml.encode())
new.update({
 'manifest_version':2,'manifest_status':'runtime_model_refreeze_before_any_held_out_execution',
 'frozen_date':'2026-12-08','robot_radius_m':radius,
 'supersedes_manifest':str(old_path.relative_to(ROOT)),
 'supersession_reason':'Record current qualified model source and conservative rounded-up footprint; correct grid algorithm name; retain every scenario/world/map/start/goal/seed. Historical source-hash physical equivalence is not established.',
 'runtime_contract':str(contract_path.relative_to(ROOT)),
 'original_manifest_sha256':sha(old_bytes),
 'geometry_hash_semantics':'SHA-256 of concatenated description and simulation Xacro source bytes, including safety plugin configuration; physical_model_sha256 separately covers canonical collision/inertial/joint XML',
})
identity_keys=('scenario_id','layout_id','category','split','world_sha256','world_file','map_yaml','map_yaml_sha256','scenario_seed','start_pose','goal_pose','goal_tolerance_m','timeout_sim_s')
identity=lambda m:[{k:r[k] for k in identity_keys} for r in m['scenarios']]
assert identity(new)==identity(old)
contract={
 'status':'user_authorized_working_runtime_snapshot_not_official_capstone_acceptance',
 'version':'4','git_head':subprocess.check_output(['git','rev-parse','HEAD'],cwd=ROOT,text=True).strip(),
 'dirty_working_tree':True,'manifest':str(new_path.relative_to(ROOT)),
 'model':{'source_sha256':source_hash,'physical_model_sha256':sha(physical_xml.encode()),'expanded_urdf_sha256':sha(model.encode()),
 'source_files':{str(x.relative_to(ROOT)):sha(x.read_bytes()) for x in source_paths},
 'physical_body_circumscribed_radius_m':actual_radius,'conservative_planning_radius_m':radius,'planning_margin_m':.05,
 'wheel_radius_m':.065,'wheel_separation_m':.290,'rear_support':'fixed sphere sliding approximation; physical contact/slip limitations disclosed'},
 'sensors':{'laser_samples':360,'min_range_m':.08,'max_range_m':10.,'rate_sim_hz':20,'positive_infinity':'no-return accepted only through configured bounded preprocessing; NaN/negative/too-close rejected'},
 'action':{'interface':'TwistStamped /cmd_vel_policy; sole supervisor Twist /cmd_vel; downstream watchdog to guarded topic','diff_drive_limits':{'linear_mps':.25,'angular_radps':.7,'linear_acceleration_mps2':.12,'angular_acceleration_radps2':.6},'currently_qualified_policy_caps':{'linear_mps':.02,'angular_radps':.04},'higher_caps':'NOT YET QUALIFIED'},
 'safety':{'watchdog_wall_s':.3,'heartbeat_guard_wall_s':.25,'stop_acceptance_wall_s':.85,'stop_observation_dwell_sim_s':.2,'explicit_arm_each_epoch':True,'no_automatic_rearm':True},
 'reference_path':'Dijkstra grid route with footprint inflation; report grid-reference SPL separately from exact-continuous SPL, which is unavailable',
 'evidence':str(BASE.relative_to(ROOT)),
}
new_path.write_text(yaml.safe_dump(new,sort_keys=False),encoding='utf-8')
contract_path.write_text(yaml.safe_dump(contract,sort_keys=False),encoding='utf-8')
protocol=yaml.safe_load(protocol_bytes)
protocol['protocol_version']='1.0.0-draft.4'
protocol['benchmark']['scenario_manifest']=str(new_path.relative_to(ROOT))
protocol['benchmark']['scenario_manifest_sha256']=sha(new_path.read_bytes())
held=[r for r in new['scenarios'] if r['split']=='held_out_test']
protocol['benchmark']['held_out_test_scenario_list_sha256']=sha(json.dumps(held,sort_keys=True,separators=(',',':')).encode())
protocol['benchmark']['supersedes_scenario_manifest']=str(old_path.relative_to(ROOT))
protocol['benchmark']['runtime_contract']=str(contract_path.relative_to(ROOT))
protocol_path.write_text(yaml.safe_dump(protocol,sort_keys=False),encoding='utf-8')
report={'result':'PASS','scenario_count':len(route_rows),'world_count':len(world_cache),'unchanged_scenario_identity':True,
 'identity_keys':identity_keys,'scenario_identity_sha256':sha(json.dumps(identity(new),sort_keys=True,separators=(',',':')).encode()),
 'previous_manifest_preserved':old_path.read_bytes()==old_bytes,'previous_model_physical_equivalence':'UNVERIFIED',
 'current_model_sha256':source_hash,'manifest_sha256':sha(new_path.read_bytes()),'physical_model_sha256':sha(physical_xml.encode()),
 'reference_lengths_changed':sum(r['old_grid_reference_m']!=r['new_grid_reference_m'] for r in route_rows),
 'routes':route_rows}
(BASE/'freeze_verification.json').write_text(json.dumps(report,indent=2))
print(json.dumps({k:v for k,v in report.items() if k!='routes'},indent=2))

from pathlib import Path
import json
from geometry_msgs.msg import PoseWithCovarianceStamped
from robot_aplus_rl.ros_policy_inputs import _planar_yaw
from robot_aplus_rl.map_localization import localization_covariance_is_valid, message_publisher_gid
base=Path(__file__).parent
rows=[json.loads(line) for line in (base/"localized_loss_01/supervisor.jsonl").read_text().splitlines()]
event=next(row["source"] for row in rows if row["event"]=="localization_input_record" and row["source"]["event"]=="amcl_pose")
p=PoseWithCovarianceStamped()
for field,value in zip(("x","y","z","w"),event["rotation"],strict=True): setattr(p.pose.pose.orientation,field,value)
p.pose.covariance=event["covariance"]
result=dict(covariance_valid=localization_covariance_is_valid(p.pose.covariance),yaw=_planar_yaw(p.pose.pose.orientation),publisher_gid=message_publisher_gid(event),frame=event["frame_id"],position=event["position"],limitation="Original endpoint graph at pose callback was not recorded; numeric validity alone cannot prove graph timing cause.")
(base/"failed_pose_numeric_replay.json").write_text(json.dumps(result,indent=2))
print(json.dumps(result,indent=2))

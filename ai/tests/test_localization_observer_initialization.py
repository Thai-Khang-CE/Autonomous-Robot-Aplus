from pathlib import Path
import sys
import pytest
rclpy=pytest.importorskip("rclpy")
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/"scripts"))
from verify_stage_c_navigation_prearm import ReadinessObserver


def test_actual_zero_only_observer_accepts_localization_goal_without_simulation():
    assert not rclpy.ok(),"isolated constructor fixture needs no active default context"
    rclpy.init(domain_id=231)
    node=None
    try:
        node=ReadinessObserver("fixture-boot",localized_policy_goal_map=(1.,2.))
        assert node.localized_policy_goal_map==(1.,2.)
        assert node.require_map_odom_tf is False
        assert node.final_rows==node.candidate_rows==node.goal_rows==[]
        assert not node.nav2_goal_authorized
    finally:
        if node is not None:node.destroy_node()
        rclpy.shutdown()

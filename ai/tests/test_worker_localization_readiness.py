from types import SimpleNamespace
from unittest.mock import Mock
import json

from robot_aplus_rl.ros_policy_worker import PolicyWorkerNode


def test_readiness_diagnostic_does_not_infer_publish_or_arm():
    node=object.__new__(PolicyWorkerNode)
    node._inputs=Mock()
    node._adapter=Mock()
    node._publisher=Mock()
    node._inputs.snapshot.return_value=SimpleNamespace(clock_epoch=4,
        is_localization_required=True,has_valid_localization=False,
        localization_reason="localization_missing")
    node._inputs.localization_subscription_readiness.return_value={
        "has_matched_subscriptions":True,"diagnostic_only_not_arm_authorization":True}
    response=node._input_readiness(None,SimpleNamespace())
    status=json.loads(response.message)
    assert response.success
    assert not status["has_valid_localization"]
    assert status["diagnostic_only_not_arm_authorization"]
    assert status["epoch"]==4
    node._adapter.tick.assert_not_called()
    node._publisher.publish.assert_not_called()

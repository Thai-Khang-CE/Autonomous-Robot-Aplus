"""Timing wrappers preserve actual async dispatch and failure propagation."""
import asyncio
import json
from types import SimpleNamespace
import pytest
pytest.importorskip("rclpy")
from rclpy.executors import SingleThreadedExecutor
from robot_aplus_rl.ros_executor_timing import DiagnosticSingleThreadedExecutor
from robot_aplus_rl.runtime_timing import RuntimeTimingRecorder
from robot_aplus_rl.ros_executor_lifecycle import ObserverExecutorThread


def data(path):
    value=json.loads(path.read_text())
    return [dict(zip(value["operation_columns"],row,strict=True)) for row in value["operations"]]


def test_async_result_and_thread_cpu_boundaries_are_recorded(tmp_path):
    path=tmp_path/"timing.json"
    recorder=RuntimeTimingRecorder(path)
    async def operation():
        await asyncio.sleep(0)
        return 17
    assert asyncio.run(recorder.measure_async("async",operation))==17
    recorder.close()
    row=data(path)[0]
    assert row["operation"]=="async" and row["succeeded"]
    assert row["started_ns"]<=row["completed_ns"]
    assert row["thread_cpu_started_ns"]<=row["thread_cpu_completed_ns"]


def test_subscription_original_take_and_callback_run_exactly_once(monkeypatch,tmp_path):
    path=tmp_path/"timing.json"
    recorder=RuntimeTimingRecorder(path)
    counts={"take":0,"callback":0}
    def take(self,sub):
        counts["take"]+=1
        async def execute():
            counts["callback"]+=1
            return "result"
        return execute
    monkeypatch.setattr(SingleThreadedExecutor,"_take_subscription",take)
    executor=object.__new__(DiagnosticSingleThreadedExecutor)
    executor._sigint_gc=None
    executor._operation_diagnostics=recorder
    executor._subscription_descriptors={}
    operation=executor._take_subscription(SimpleNamespace(topic_name="/clock"))
    assert counts=={"take":1,"callback":0}
    assert asyncio.run(operation())=="result"
    assert counts=={"take":1,"callback":1}
    recorder.close()
    assert [row["operation"] for row in data(path)]==[
        "subscription_take:/clock","subscription_callback:/clock"]


@pytest.mark.parametrize("phase",["take","callback"])
def test_original_runtime_error_is_preserved_without_retry(monkeypatch,tmp_path,phase):
    path=tmp_path/"timing.json"
    recorder=RuntimeTimingRecorder(path)
    error=RuntimeError("original subscription failure")
    def take(self,sub):
        if phase=="take":raise error
        async def execute():
            raise error
        return execute
    monkeypatch.setattr(SingleThreadedExecutor,"_take_subscription",take)
    executor=object.__new__(DiagnosticSingleThreadedExecutor)
    executor._sigint_gc=None
    executor._operation_diagnostics=recorder
    executor._subscription_descriptors={}
    with pytest.raises(RuntimeError) as caught:
        operation=executor._take_subscription(SimpleNamespace(topic_name="/scan"))
        asyncio.run(operation())
    assert caught.value is error
    recorder.close()
    assert data(path)[-1]["succeeded"] is False


def test_empty_take_does_not_create_a_callback(monkeypatch,tmp_path):
    path=tmp_path/"timing.json"
    recorder=RuntimeTimingRecorder(path)
    monkeypatch.setattr(SingleThreadedExecutor,"_take_subscription",lambda self,sub:None)
    executor=object.__new__(DiagnosticSingleThreadedExecutor)
    executor._sigint_gc=None
    executor._operation_diagnostics=recorder
    executor._subscription_descriptors={}
    assert executor._take_subscription(SimpleNamespace(topic_name="/tf")) is None
    recorder.close()
    assert len(data(path))==1


def test_unknown_private_api_is_rejected_before_ros_initialization(monkeypatch):
    monkeypatch.setattr(SingleThreadedExecutor,"_take_subscription",lambda self,sub,extra:None)
    with pytest.raises(RuntimeError,match="unsupported"):
        DiagnosticSingleThreadedExecutor(None)


def test_optional_spin_measurement_keeps_executor_failure_fail_closed(tmp_path):
    path=tmp_path/"timing.json"
    recorder=RuntimeTimingRecorder(path)
    error=RuntimeError("native take fault")
    executor=SimpleNamespace(context=SimpleNamespace(ok=lambda:True),
                             shutdown=lambda **kwargs:True)
    def spin_once(**kwargs):
        raise error
    executor.spin_once=spin_once
    worker=ObserverExecutorThread(executor,diagnostics=recorder)
    worker.start();worker.join(timeout=3)
    assert not worker.is_alive() and worker.failure is error
    with pytest.raises(RuntimeError,match="callback failed"):
        worker.require_healthy()
    recorder.close()
    assert data(path)[-1]["operation"]=="observer_spin_once"
    assert data(path)[-1]["succeeded"] is False


@pytest.mark.parametrize("fail",[False,True])
def test_harness_candidate_prep_and_actual_publish_are_separate_scopes(tmp_path,fail):
    from unittest.mock import Mock
    from verify_navigation_safety import ReadinessObserver
    path=tmp_path/"timing.json"
    recorder=RuntimeTimingRecorder(path)
    node=object.__new__(ReadinessObserver)
    node.runtime_diagnostics=recorder
    error=RuntimeError("publisher fault")
    publish=Mock(side_effect=error if fail else None)
    node.candidates=SimpleNamespace(publish=publish)
    if fail:
        with pytest.raises(RuntimeError) as caught:
            node.publish_candidate(.02,-.01)
        assert caught.value is error
    else:
        node.publish_candidate(.02,-.01)
    publish.assert_called_once()
    message=publish.call_args.args[0]
    assert message.header.frame_id=="base_link"
    assert message.twist.linear.x==.02 and message.twist.angular.z==-.01
    recorder.close()
    rows=data(path)
    inner=next(row for row in rows if row["operation"]=="harness_candidate_publish_call")
    outer=next(row for row in rows if row["operation"]=="harness_publish_candidate")
    assert outer["started_ns"]<=inner["started_ns"]<=inner["completed_ns"]<=outer["completed_ns"]
    assert inner["succeeded"] is not fail and outer["succeeded"] is not fail


def test_two_clock_subscriptions_keep_distinct_callback_and_qos_identity(tmp_path):
    path=tmp_path/"timing.json"
    recorder=RuntimeTimingRecorder(path)
    recorder.metadata["subscription_descriptors"]=[]
    executor=object.__new__(DiagnosticSingleThreadedExecutor)
    executor._sigint_gc=None
    executor._operation_diagnostics=recorder
    executor._subscription_descriptors={}
    def time_source(message):pass
    def application_clock(message):pass
    profile=SimpleNamespace(reliability="RELIABLE",durability="VOLATILE",
                            history="KEEP_LAST",depth=10,liveliness="AUTOMATIC")
    first=SimpleNamespace(topic_name="/clock",callback=time_source,msg_type=type(None),
                          callback_group=object(),qos_profile=profile)
    second=SimpleNamespace(topic_name="/clock",callback=application_clock,msg_type=type(None),
                           callback_group=object(),qos_profile=profile)
    a=executor._subscription_label(first)
    b=executor._subscription_label(second)
    assert a!=b and executor._subscription_label(first)==a
    assert len(recorder.metadata["subscription_descriptors"])==2
    recorder.close()
    assert len(json.loads(path.read_text())["metadata"]["subscription_descriptors"])==2

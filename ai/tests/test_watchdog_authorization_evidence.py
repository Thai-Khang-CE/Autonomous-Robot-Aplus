"""Fault-inject acceptance evidence; stale receipt alone cannot imply acceptance."""
from pathlib import Path
import sys

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]/'evidence/navigation_startup_order_20261210'))
from watchdog_authorization_audit import audit_authorization


def status(source, **changes):
    return dict(event='downstream_status', source_wall=source, clock='CLOCK_MONOTONIC',
                boot_id='boot', pid=21, epoch=0, valid=True, **changes)


def evidence():
    common = dict(clock='CLOCK_MONOTONIC', boot_id='boot', pid=31, epoch=0)
    return [status(99.9),
        dict(common, event='arm_transition', accepted=True, status_wall=99.9, monotonic_ns=100_000_000_000),
        status(100.1), dict(common, event='supervisor_decision', has_arm_authorization=True,
            downstream_source_at=100.1, evaluated_at=100.2, monotonic_ns=100_210_000_000)]


def audit(rows):
    return audit_authorization(rows, boot_id='boot', supervisor_pid=31, watchdog_pid=21)


def test_old_receipt_before_arm_is_distinct_from_fresh_authorization():
    rows = [status(90.0), *evidence()]
    assert audit(rows)['result'] == 'PASS'
    assert audit(rows)['max_authorization_source_age_ms'] == pytest.approx(100)


@pytest.mark.parametrize('field', ['evaluated_at', 'downstream_source_at'])
def test_stale_or_future_source_cannot_authorize(field):
    rows = evidence()
    rows[-1][field] = 100.5 if field == 'evaluated_at' else 100.3
    assert audit(rows)['result'] == 'FAIL'


@pytest.mark.parametrize('field,value', [('epoch', 1), ('pid', 22), ('boot_id', 'other'), ('valid', False)])
def test_source_identity_or_validity_mismatch_fails(field, value):
    rows = evidence()
    rows[-2][field] = value
    assert audit(rows)['result'] == 'FAIL'


def test_stale_arm_source_fails_even_with_fresh_later_decisions():
    rows = evidence()
    rows[1]['monotonic_ns'] = 100_300_000_000
    assert audit(rows)['result'] == 'FAIL'


def test_missing_status_evidence_fails():
    assert audit(evidence()[1:])['result'] == 'FAIL'


@pytest.mark.parametrize('value', [float('nan'), float('inf'), None])
def test_nonfinite_or_missing_evaluation_fails(value):
    rows = evidence()
    rows[-1]['evaluated_at'] = value
    assert audit(rows)['result'] == 'FAIL'


def test_zero_only_trace_without_explicit_arm_cannot_qualify():
    assert audit([status(10.0)])['result'] == 'FAIL'

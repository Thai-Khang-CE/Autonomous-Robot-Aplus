"""Audit recorded authorization decisions, keeping raw delivery age separate."""
import math


def audit_authorization(events, *, boot_id, supervisor_pid, watchdog_pid, epoch=0):
    errors = []
    statuses = {}
    ages = []
    accepted_arms = 0
    armed_decisions = 0
    for event in events:
        name = event.get('event')
        if name == 'downstream_status':
            source = event.get('source_wall')
            statuses[source] = event
            continue
        is_arm_accepted = name == 'arm_transition' and event.get('accepted') is True
        is_authorized = name == 'supervisor_decision' and event.get('has_arm_authorization') is True
        if not (is_arm_accepted or is_authorized):
            continue
        if (event.get('clock') != 'CLOCK_MONOTONIC' or event.get('boot_id') != boot_id
                or event.get('pid') != supervisor_pid or event.get('epoch') != epoch):
            errors.append('Authorization event clock/process/epoch mismatch')
            continue
        source = event.get('status_wall') if is_arm_accepted else event.get('downstream_source_at')
        # Arm trace is emitted after evaluation. Its later timestamp provides a
        # conservative age bound; an excessive bound is inconclusive and fails.
        evaluation = (event.get('monotonic_ns', 0)/1e9 if is_arm_accepted
                      else event.get('evaluated_at'))
        if (not isinstance(source, (int, float)) or not isinstance(evaluation, (int, float))
                or not math.isfinite(source) or not math.isfinite(evaluation)):
            errors.append('Authorization is missing finite source/evaluation time')
            continue
        status = statuses.get(source)
        if (status is None or status.get('clock') != 'CLOCK_MONOTONIC'
                or status.get('boot_id') != boot_id or status.get('pid') != watchdog_pid
                or status.get('epoch') != epoch or status.get('valid') is not True):
            errors.append('Authorization lacks a preceding valid current-epoch downstream status')
        age = evaluation-source
        ages.append(age)
        if not -.000002 <= age <= .300:
            errors.append('Authorized downstream source age is outside unchanged freshness bounds')
        recorded = event.get('monotonic_ns', 0)/1e9
        if evaluation > recorded+.000002:
            errors.append('Authorization evaluation is later than its trace record')
        if is_arm_accepted:
            accepted_arms += 1
        else:
            armed_decisions += 1
    if accepted_arms != 1 or armed_decisions == 0:
        errors.append('Expected one explicit accepted arm and recorded authorized decisions')
    return dict(result='PASS' if not errors else 'FAIL', errors=errors,
        accepted_arm_count=accepted_arms, authorized_decision_count=armed_decisions,
        max_authorization_source_age_ms=max(ages)*1000 if ages else None,
        limit_ms=300, future_tolerance_s=.000002,
        scope='Authorization source-age evidence; received statuses are not acceptance events')

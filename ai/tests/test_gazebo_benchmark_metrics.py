from __future__ import annotations

import pytest

from robot_aplus_rl.gazebo_benchmark_metrics import (
    aggregate_episodes,
    paired_cluster_bootstrap_success_difference,
)


def episode(episode_id: str, **updates: object) -> dict[str, object]:
    return {
        "episode_id": episode_id,
        "policy": "ppo",
        "category": "open",
        "outcome": "success",
        "elapsed_sim_s": 12.0,
        "time_to_goal_sim_s": 10.0,
        "path_length_m": 8.0,
        "feasible_reference_path_m": 6.0,
        "collision_events": 0,
        "safety_stops": 0,
        "velocity_clamps": 0,
        "watchdog_expirations": 0,
        "stale_sensor_events": 0,
        "rejected_commands": 0,
        "supervisor_candidate_publish_ticks": None,
        "supervisor_action_modification_ticks": None,
        **updates,
    }


def find_aggregate(result: dict[str, object], category: str | None = None) -> dict[str, object]:
    rows = result["aggregates"]
    assert isinstance(rows, list)
    return next(row for row in rows if row["category"] == category)


def test_infrastructure_failures_are_reported_but_excluded_from_navigation_rates() -> None:
    rows = [
        episode("success"),
        episode("timeout", outcome="timeout", time_to_goal_sim_s=None),
        episode("infra", outcome="infrastructure_failure", elapsed_sim_s=None,
                time_to_goal_sim_s=None, path_length_m=None),
    ]
    result = aggregate_episodes(rows)
    stats = find_aggregate(result)
    assert stats["attempted_episode_count"] == 3
    assert stats["valid_episode_count"] == 2
    assert stats["infrastructure_failure_count"] == 1
    assert stats["success_rate"] == 0.5
    assert stats["timeout_rate"] == 0.5
    assert stats["infrastructure_failure_rate_attempted"] == pytest.approx(1 / 3)
    assert stats["outcome_counts"]["success"] == 1
    assert stats["outcome_rate_ci95"]["success"] is not None
    assert stats["event_totals"]["watchdog_expirations"] == 0
    assert stats["event_count_coverage"]["watchdog_expirations"] == {
        "observed_episode_count": 3, "attempted_episode_count": 3, "fraction": 1.0,
    }


def test_spl_and_collision_episode_rate_are_distinct_from_event_counts() -> None:
    rows = [
        episode("success"),
        episode("collision", outcome="collision", time_to_goal_sim_s=None,
                collision_events=3, feasible_reference_path_m=6.0),
        episode("no-reference", outcome="timeout", time_to_goal_sim_s=None,
                feasible_reference_path_m=None, collision_events=0),
    ]
    stats = find_aggregate(aggregate_episodes(rows))
    assert stats["collision_episode_rate"] == pytest.approx(1 / 3)
    assert stats["event_totals"]["collision_events"] == 3
    assert stats["spl_eligible_episode_count"] == 2
    assert stats["spl_coverage_valid_fraction"] == pytest.approx(2 / 3)
    assert stats["spl_mean"] == pytest.approx(0.375)


def test_time_to_goal_uses_successes_only_and_safety_abort_is_a_valid_outcome() -> None:
    rows = [episode("success-a", time_to_goal_sim_s=10.0),
            episode("success-b", elapsed_sim_s=15.0, time_to_goal_sim_s=14.0),
            episode("stop", outcome="safety_abort", time_to_goal_sim_s=None, safety_stops=1)]
    stats = find_aggregate(aggregate_episodes(rows))
    assert stats["mean_time_to_goal_sim_s"] == 12.0
    assert stats["median_time_to_goal_sim_s"] == 12.0
    assert stats["safety_abort_rate"] == pytest.approx(1 / 3)
    assert stats["valid_episode_count"] == 3


def test_missing_safety_event_counts_are_not_reported_as_zero() -> None:
    missing = episode("missing")
    missing.pop("watchdog_expirations")
    stats = find_aggregate(aggregate_episodes([missing]))
    assert stats["event_totals"]["watchdog_expirations"] is None
    assert stats["event_observed_subtotals"]["watchdog_expirations"] is None
    assert stats["event_count_coverage"]["watchdog_expirations"] == {
        "observed_episode_count": 0, "attempted_episode_count": 1, "fraction": 0.0,
    }


def test_partial_safety_event_coverage_keeps_unknown_total_and_observed_subtotal() -> None:
    known = episode("known", watchdog_expirations=2)
    unknown = episode("unknown")
    unknown["watchdog_expirations"] = None
    stats = find_aggregate(aggregate_episodes([known, unknown]))
    assert stats["event_totals"]["watchdog_expirations"] is None
    assert stats["event_observed_subtotals"]["watchdog_expirations"] == 2
    assert stats["event_count_coverage"]["watchdog_expirations"] == {
        "observed_episode_count": 1, "attempted_episode_count": 2, "fraction": 0.5,
    }


def test_supervisor_action_metrics_preserve_unknown_and_report_partial_coverage() -> None:
    measured = episode(
        "measured", supervisor_candidate_publish_ticks=10,
        supervisor_action_modification_ticks=3,
    )
    unmeasured = episode("unmeasured")
    stats = find_aggregate(aggregate_episodes([measured, unmeasured]))
    assert stats["event_totals"]["supervisor_candidate_publish_ticks"] is None
    assert stats["event_observed_subtotals"]["supervisor_candidate_publish_ticks"] == 10
    assert stats["event_count_coverage"]["supervisor_candidate_publish_ticks"] == {
        "observed_episode_count": 1, "attempted_episode_count": 2, "fraction": 0.5,
    }
    assert stats["event_totals"]["supervisor_action_modification_ticks"] is None
    assert stats["event_observed_subtotals"]["supervisor_action_modification_ticks"] == 3


def test_empty_input_returns_no_policy_aggregates() -> None:
    assert aggregate_episodes([]) == {
        "contract_status": "working_protocol_unratified",
        "attempted_episode_count": 0,
        "aggregates": [],
    }


@pytest.mark.parametrize("updates", [
    {"category": "unknown"},
    {"outcome": "infrastructure_error"},
    {"elapsed_sim_s": float("nan")},
    {"path_length_m": -1},
    {"collision_events": True},
    {"feasible_reference_path_m": 0},
    {"outcome": "success", "time_to_goal_sim_s": None},
    {"outcome": "timeout", "time_to_goal_sim_s": 1.0},
])
def test_invalid_episode_values_are_rejected(updates: dict[str, object]) -> None:
    with pytest.raises(ValueError):
        aggregate_episodes([episode("invalid", **updates)])


def test_duplicate_episode_identity_is_rejected_per_policy() -> None:
    with pytest.raises(ValueError, match="duplicate episode_id"):
        aggregate_episodes([episode("same"), episode("same", category="narrow")])


def test_policy_and_category_aggregates_are_separate() -> None:
    ppo = episode("ppo-open")
    sac = episode("sac-narrow", policy="sac", category="narrow")
    result = aggregate_episodes([ppo, sac])
    assert result["attempted_episode_count"] == 2
    assert find_aggregate(result, "open")["policy"] == "ppo"
    sac_rows = result["aggregates"]
    assert isinstance(sac_rows, list)
    assert any(row["policy"] == "sac" and row["category"] == "narrow" for row in sac_rows)



def test_success_time_cannot_exceed_episode_duration() -> None:
    with pytest.raises(ValueError, match="cannot exceed"):
        aggregate_episodes([episode("bad-duration", elapsed_sim_s=2.0, time_to_goal_sim_s=3.0)])



def test_infrastructure_only_group_has_null_navigation_rates() -> None:
    stats = find_aggregate(aggregate_episodes([
        episode("infra-only", outcome="infrastructure_failure", elapsed_sim_s=None,
                time_to_goal_sim_s=None, path_length_m=None)
    ]))
    assert stats["valid_episode_count"] == 0
    assert stats["success_rate"] is None
    assert stats["outcome_rate_ci95"]["success"] is None
    assert stats["spl_mean"] is None


def paired_episode(
    episode_id: str, policy: str, category: str, cluster_id: str, outcome: str,
) -> dict[str, object]:
    values: dict[str, object] = {
        "episode_id": episode_id,
        "policy": policy,
        "category": category,
        "outcome": outcome,
        "elapsed_sim_s": 12.0,
        "time_to_goal_sim_s": 10.0 if outcome == "success" else None,
        "path_length_m": 8.0,
        "feasible_reference_path_m": 6.0,
        "world_sha256": cluster_id,
    }
    if outcome == "infrastructure_failure":
        values.update(elapsed_sim_s=None, path_length_m=None)
    return values


def make_paired_fixture() -> tuple[list[dict[str, object]], list[dict[str, object]]]:
    policy_a_rows = []
    policy_b_rows = []
    for category in ("open", "indoor", "narrow"):
        for cluster_index, a_success, b_success in (
            (0, False, True),
            (1, False, False),
            (2, True, True),
        ):
            cluster = f"{category}-world-{cluster_index}"
            episode_id = f"{category}-{cluster_index}"
            policy_a_rows.append(paired_episode(
                episode_id, "ppo", category, cluster,
                "success" if a_success else "timeout",
            ))
            policy_b_rows.append(paired_episode(
                episode_id, "sac", category, cluster,
                "success" if b_success else "timeout",
            ))
    return policy_a_rows, policy_b_rows


def test_paired_cluster_bootstrap_is_deterministic_and_stratified_by_category() -> None:
    policy_a, policy_b = make_paired_fixture()
    first = paired_cluster_bootstrap_success_difference(
        policy_a, policy_b, policy_a="ppo", policy_b="sac",
        resamples=500, seed=2026,
    )
    second = paired_cluster_bootstrap_success_difference(
        policy_a, policy_b, policy_a="ppo", policy_b="sac",
        resamples=500, seed=2026,
    )
    assert first == second
    assert first["point_estimate"] == pytest.approx(1 / 3)
    assert first["category_cluster_counts"] == {
        "open": 3, "indoor": 3, "narrow": 3,
    }
    assert first["cluster_unit"] == "world_sha256"


def test_paired_cluster_bootstrap_reports_infrastructure_pair_exclusions() -> None:
    policy_a, policy_b = make_paired_fixture()
    policy_a[0] = paired_episode(
        "open-0", "ppo", "open", "open-world-0", "infrastructure_failure",
    )
    result = paired_cluster_bootstrap_success_difference(
        policy_a, policy_b, policy_a="ppo", policy_b="sac",
        resamples=500, seed=7,
    )
    assert result["infrastructure_excluded_pair_count"] == 1
    assert result["infrastructure_disagreement_count"] == 1
    assert result["valid_paired_scenario_count"] == 8


@pytest.mark.parametrize("mismatch", ["ids", "category", "world"])
def test_paired_cluster_bootstrap_rejects_unpaired_scenarios(mismatch: str) -> None:
    policy_a, policy_b = make_paired_fixture()
    if mismatch == "ids":
        policy_b[0]["episode_id"] = "different-id"
    elif mismatch == "category":
        policy_b[0]["category"] = "narrow"
    else:
        policy_b[0]["world_sha256"] = "other-world"
    with pytest.raises(ValueError, match="paired"):
        paired_cluster_bootstrap_success_difference(
            policy_a, policy_b, policy_a="ppo", policy_b="sac",
            resamples=100, seed=1,
        )


def test_paired_cluster_bootstrap_requires_multiple_worlds_per_category() -> None:
    policy_a, policy_b = make_paired_fixture()
    only_one_cluster = [
        row for row in policy_a
        if row["category"] != "narrow" or row["episode_id"] == "narrow-0"
    ]
    only_one_other = [
        row for row in policy_b
        if row["category"] != "narrow" or row["episode_id"] == "narrow-0"
    ]
    with pytest.raises(ValueError, match="at least two world clusters"):
        paired_cluster_bootstrap_success_difference(
            only_one_cluster, only_one_other, policy_a="ppo", policy_b="sac",
            resamples=100, seed=1,
        )



def test_report_compares_all_methods_only_for_complete_paired_coverage():
    from robot_aplus_rl.benchmark_result_ingestion import _paired_heldout_report

    ppo, sac = make_paired_fixture()
    nav2 = [{**row, "policy": "nav2"} for row in ppo]
    rows = ppo + sac + nav2
    protocol = {"paired_bootstrap_resamples": 100, "paired_bootstrap_seed": 13}
    assert _paired_heldout_report(rows, protocol, complete_coverage=False)["status"] == "not_run"

    report = _paired_heldout_report(rows, protocol, complete_coverage=True)
    by_pair = {(row["policy_a"], row["policy_b"]): row for row in report["comparisons"]}
    assert set(by_pair) == {("nav2", "ppo"), ("nav2", "sac"), ("ppo", "sac")}
    assert by_pair["nav2", "ppo"]["point_estimate"] == 0
    assert by_pair["ppo", "sac"]["point_estimate"] == pytest.approx(1 / 3)
    assert all(pair["status"] == "estimated" and pair["bootstrap_seed"] == 13
               for pair in by_pair.values())
    assert _paired_heldout_report(list(reversed(rows)), protocol, complete_coverage=True) == report


def test_pooled_contrast_weights_valid_scenario_pairs_on_uneven_rosters():
    ppo, sac = make_paired_fixture()
    # Preserve three clusters in each category but add a second valid pair in
    # the open cluster where SAC alone succeeds.
    ppo.append(paired_episode("open-extra", "ppo", "open", "open-world-0", "timeout"))
    sac.append(paired_episode("open-extra", "sac", "open", "open-world-0", "success"))
    result = paired_cluster_bootstrap_success_difference(
        ppo, sac, policy_a="ppo", policy_b="sac", resamples=100, seed=7,
    )

    assert result["valid_paired_scenario_count"] == 10
    assert result["point_estimate"] == pytest.approx((1 / 2 + 1 / 3 + 1 / 3) / 3)
    assert result["category_success_rate_differences"]["open"] == pytest.approx(1 / 2)
    pooled = result["pooled_valid_pair_contrast"]
    assert pooled["point_estimate"] == pytest.approx(4 / 10)
    assert pooled["weighting"] == "equal_valid_scenario_pair_weight"
    low, high = pooled["cluster_bootstrap_ci95"]
    assert low <= pooled["point_estimate"] <= high


def test_unestimable_paired_report_retains_infrastructure_denominators():
    from robot_aplus_rl.benchmark_result_ingestion import _paired_heldout_report

    ppo, sac = make_paired_fixture()
    ppo = [
        paired_episode(str(row["episode_id"]), "ppo", "narrow", str(row["world_sha256"]),
                       "infrastructure_failure")
        if row["category"] == "narrow" else row
        for row in ppo
    ]
    sac = [
        paired_episode(str(row["episode_id"]), "sac", "narrow", str(row["world_sha256"]),
                       "infrastructure_failure")
        if row["episode_id"] == "narrow-0" else row
        for row in sac
    ]
    comparison, = _paired_heldout_report(ppo + sac, {}, complete_coverage=True)["comparisons"]
    assert comparison["status"] == "not_estimable"
    assert comparison["category_valid_paired_scenario_counts"] == {"open": 3, "indoor": 3, "narrow": 0}
    assert comparison["category_cluster_counts"] == {"open": 3, "indoor": 3, "narrow": 0}
    assert comparison["infrastructure_excluded_pair_count"] == 3
    assert comparison["infrastructure_disagreement_count"] == 2
    assert comparison["valid_paired_scenario_count"] == 6
    assert "point_estimate" not in comparison

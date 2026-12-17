"""Aggregate recorded Gazebo navigation episodes without running simulations.

The aggregation rules in this module are a draft Stage C-SIM contract. They do
not define or imply project-approved acceptance criteria.
"""

from __future__ import annotations

import math
import random
from collections import defaultdict
from collections.abc import Iterable, Mapping
from statistics import fmean, median
from typing import Any


CATEGORIES = ("open", "indoor", "narrow")
OUTCOMES = ("success", "collision", "timeout", "safety_abort", "infrastructure_failure")
EVENT_FIELDS = (
    "collision_events",
    "safety_stops",
    "velocity_clamps",
    "watchdog_expirations",
    "stale_sensor_events",
    "rejected_commands",
    "supervisor_candidate_publish_ticks",
    "supervisor_action_modification_ticks",
)


def _required_text(record: Mapping[str, Any], field: str) -> str:
    value = record.get(field)
    if not isinstance(value, str) or not value.strip():
        raise ValueError(f"{field} must be a non-empty string")
    return value.strip()


def _optional_number(record: Mapping[str, Any], field: str) -> float | None:
    value = record.get(field)
    if value is None:
        return None
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise ValueError(f"{field} must be a finite non-negative number or null")
    number = float(value)
    if not math.isfinite(number) or number < 0:
        raise ValueError(f"{field} must be a finite non-negative number or null")
    return number


def _validate_record(record: Mapping[str, Any]) -> dict[str, Any]:
    episode_id = _required_text(record, "episode_id")
    policy = _required_text(record, "policy")
    category = _required_text(record, "category")
    outcome = _required_text(record, "outcome")
    if category not in CATEGORIES:
        raise ValueError(f"unsupported category: {category}")
    if outcome not in OUTCOMES:
        raise ValueError(f"unsupported outcome: {outcome}")

    elapsed = _optional_number(record, "elapsed_sim_s")
    path_length = _optional_number(record, "path_length_m")
    goal_time = _optional_number(record, "time_to_goal_sim_s")
    reference_length = _optional_number(record, "feasible_reference_path_m")
    if reference_length == 0:
        raise ValueError("feasible_reference_path_m must be positive when provided")

    if outcome != "infrastructure_failure" and (elapsed is None or path_length is None):
        raise ValueError("non-infrastructure outcomes require elapsed_sim_s and path_length_m")
    if outcome == "success" and goal_time is None:
        raise ValueError("success outcomes require time_to_goal_sim_s")
    if outcome != "success" and goal_time is not None:
        raise ValueError("time_to_goal_sim_s is only valid for a success outcome")
    if outcome == "success" and elapsed is not None and goal_time is not None and goal_time > elapsed:
        raise ValueError("time_to_goal_sim_s cannot exceed elapsed_sim_s")

    events: dict[str, int | None] = {}
    for field in EVENT_FIELDS:
        value = record.get(field)
        if value is None:
            events[field] = None
            continue
        if isinstance(value, bool) or not isinstance(value, int) or value < 0:
            raise ValueError(f"{field} must be a non-negative integer or null")
        events[field] = value

    return {
        "episode_id": episode_id,
        "policy": policy,
        "category": category,
        "outcome": outcome,
        "elapsed_sim_s": elapsed,
        "path_length_m": path_length,
        "time_to_goal_sim_s": goal_time,
        "feasible_reference_path_m": reference_length,
        **events,
    }


def _wilson_interval(successes: int, count: int) -> tuple[float, float] | None:
    if count == 0:
        return None
    z = 1.96
    proportion = successes / count
    denominator = 1 + z * z / count
    centre = (proportion + z * z / (2 * count)) / denominator
    half_width = z * math.sqrt(
        proportion * (1 - proportion) / count + z * z / (4 * count * count)
    ) / denominator
    return max(0.0, centre - half_width), min(1.0, centre + half_width)


def _summarise(records: list[dict[str, Any]]) -> dict[str, Any]:
    attempts = len(records)
    valid = [row for row in records if row["outcome"] != "infrastructure_failure"]
    valid_count = len(valid)
    successes = [row for row in valid if row["outcome"] == "success"]
    reference_eligible = [row for row in valid if row["feasible_reference_path_m"] is not None]
    outcome_counts = {
        outcome: sum(row["outcome"] == outcome for row in valid)
        for outcome in OUTCOMES if outcome != "infrastructure_failure"
    }
    infrastructure_failures = attempts - valid_count

    spl_values: list[float] = []
    for row in reference_eligible:
        if row["outcome"] != "success":
            spl_values.append(0.0)
            continue
        reference = row["feasible_reference_path_m"]
        travelled = row["path_length_m"]
        spl_values.append(reference / max(travelled, reference))

    def rate(outcome: str) -> float | None:
        return outcome_counts[outcome] / valid_count if valid_count else None

    return {
        "attempted_episode_count": attempts,
        "valid_episode_count": valid_count,
        "infrastructure_failure_count": infrastructure_failures,
        "infrastructure_failure_rate_attempted": infrastructure_failures / attempts if attempts else None,
        "infrastructure_failure_rate_ci95": _wilson_interval(infrastructure_failures, attempts),
        "outcome_counts": outcome_counts,
        "outcome_rate_ci95": {
            outcome: _wilson_interval(outcome_counts[outcome], valid_count)
            for outcome in outcome_counts
        },
        "success_rate": rate("success"),
        "collision_episode_rate": rate("collision"),
        "timeout_rate": rate("timeout"),
        "safety_abort_rate": rate("safety_abort"),
        "mean_time_to_goal_sim_s": fmean(row["time_to_goal_sim_s"] for row in successes) if successes else None,
        "median_time_to_goal_sim_s": median(row["time_to_goal_sim_s"] for row in successes) if successes else None,
        "mean_path_length_m": fmean(row["path_length_m"] for row in valid) if valid else None,
        "median_path_length_m": median(row["path_length_m"] for row in valid) if valid else None,
        "spl_eligible_episode_count": len(reference_eligible),
        "spl_coverage_valid_fraction": len(reference_eligible) / valid_count if valid_count else None,
        "spl_mean": fmean(spl_values) if spl_values else None,
        "event_totals": {
            field: sum(row[field] for row in records)
            if all(row[field] is not None for row in records) else None
            for field in EVENT_FIELDS
        },
        "event_observed_subtotals": {
            field: sum(row[field] for row in records if row[field] is not None)
            if any(row[field] is not None for row in records) else None
            for field in EVENT_FIELDS
        },
        "event_count_coverage": {
            field: {
                "observed_episode_count": sum(row[field] is not None for row in records),
                "attempted_episode_count": attempts,
                "fraction": sum(row[field] is not None for row in records) / attempts if attempts else None,
            }
            for field in EVENT_FIELDS
        },
    }


def _percentile(values: list[float], quantile: float) -> float:
    ordered = sorted(values)
    position = (len(ordered) - 1) * quantile
    lower = math.floor(position)
    upper = math.ceil(position)
    if lower == upper:
        return ordered[lower]
    weight = position - lower
    return ordered[lower] * (1.0 - weight) + ordered[upper] * weight


class InsufficientPairedCoverage(ValueError):
    """A valid comparison input lacks enough world clusters for estimation."""

    def __init__(self, category: str, coverage: dict[str, Any]) -> None:
        super().__init__(f"category '{category}' needs at least two world clusters with valid pairs")
        self.coverage = coverage


def paired_cluster_bootstrap_success_difference(
    policy_a_episodes: Iterable[Mapping[str, Any]],
    policy_b_episodes: Iterable[Mapping[str, Any]],
    *,
    policy_a: str,
    policy_b: str,
    resamples: int = 10_000,
    seed: int = 0,
) -> dict[str, Any]:
    """Compare paired success rates while resampling whole world-hash clusters.

    Infrastructure-failure pairs are excluded from the paired navigation
    denominator and reported separately. The primary contrast gives each
    category equal weight. The pooled contrast weights each valid scenario
    pair equally, so it can differ on unbalanced or screened rosters.
    With few unique worlds, both intervals remain exploratory.
    """
    if not policy_a.strip() or not policy_b.strip() or policy_a == policy_b:
        raise ValueError("policy names must be distinct non-empty strings")
    if isinstance(resamples, bool) or not isinstance(resamples, int) or resamples < 100:
        raise ValueError("resamples must be an integer of at least 100")
    if isinstance(seed, bool) or not isinstance(seed, int) or seed < 0:
        raise ValueError("seed must be a non-negative integer")

    def index_records(
        records: Iterable[Mapping[str, Any]], expected_policy: str
    ) -> dict[str, dict[str, Any]]:
        indexed: dict[str, dict[str, Any]] = {}
        for index, raw in enumerate(records):
            if not isinstance(raw, Mapping):
                raise ValueError(f"episode at index {index} must be a mapping")
            row = _validate_record(raw)
            if row["policy"] != expected_policy:
                raise ValueError(f"expected policy '{expected_policy}', got '{row['policy']}'")
            episode_id = row["episode_id"]
            if episode_id in indexed:
                raise ValueError(f"duplicate episode_id for policy: {expected_policy}/{episode_id}")
            row["world_sha256"] = _required_text(raw, "world_sha256")
            indexed[episode_id] = row
        return indexed

    rows_a = index_records(policy_a_episodes, policy_a)
    rows_b = index_records(policy_b_episodes, policy_b)
    if not rows_a or rows_a.keys() != rows_b.keys():
        raise ValueError("paired policy episodes must contain the same non-empty scenario IDs")

    pairs_by_category: dict[str, dict[str, list[tuple[bool, bool]]]] = {
        category: defaultdict(list) for category in CATEGORIES
    }
    infrastructure_excluded = 0
    infrastructure_disagreement = 0
    for episode_id in sorted(rows_a):
        row_a = rows_a[episode_id]
        row_b = rows_b[episode_id]
        if row_a["category"] != row_b["category"]:
            raise ValueError(f"paired category mismatch for scenario '{episode_id}'")
        if row_a["world_sha256"] != row_b["world_sha256"]:
            raise ValueError(f"paired world hash mismatch for scenario '{episode_id}'")
        is_infrastructure_a = row_a["outcome"] == "infrastructure_failure"
        is_infrastructure_b = row_b["outcome"] == "infrastructure_failure"
        if is_infrastructure_a or is_infrastructure_b:
            infrastructure_excluded += 1
            infrastructure_disagreement += is_infrastructure_a != is_infrastructure_b
            continue
        category = row_a["category"]
        cluster = row_a["world_sha256"]
        pairs_by_category[category][cluster].append(
            (row_a["outcome"] == "success", row_b["outcome"] == "success")
        )

    category_cluster_counts = {
        category: len(clusters) for category, clusters in pairs_by_category.items()
    }
    category_pair_counts = {
        category: sum(len(pairs) for pairs in clusters.values())
        for category, clusters in pairs_by_category.items()
    }
    coverage = {
        "category_cluster_counts": category_cluster_counts,
        "category_valid_paired_scenario_counts": category_pair_counts,
        "valid_paired_scenario_count": sum(category_pair_counts.values()),
        "infrastructure_excluded_pair_count": infrastructure_excluded,
        "infrastructure_disagreement_count": infrastructure_disagreement,
    }
    for category, cluster_count in category_cluster_counts.items():
        if cluster_count < 2:
            raise InsufficientPairedCoverage(category, coverage)

    category_differences: dict[str, float] = {}
    category_net_successes: dict[str, int] = {}
    for category, clusters in pairs_by_category.items():
        category_net_successes[category] = sum(
            success_b - success_a for rows in clusters.values() for success_a, success_b in rows
        )
        category_differences[category] = category_net_successes[category] / category_pair_counts[category]

    estimate = sum(category_differences.values()) / len(CATEGORIES)
    rng = random.Random(seed)
    bootstrap_estimates: list[float] = []
    pooled_bootstrap_estimates: list[float] = []
    for _ in range(resamples):
        category_samples: list[float] = []
        sampled_pair_count = 0
        sampled_net_successes = 0
        for category in CATEGORIES:
            clusters = pairs_by_category[category]
            cluster_ids = sorted(clusters)
            selected_ids = [rng.choice(cluster_ids) for _ in cluster_ids]
            sampled_pairs = [
                pair for cluster_id in selected_ids for pair in clusters[cluster_id]
            ]
            successes_a = sum(pair[0] for pair in sampled_pairs)
            successes_b = sum(pair[1] for pair in sampled_pairs)
            category_samples.append(successes_b / len(sampled_pairs) - successes_a / len(sampled_pairs))
            sampled_pair_count += len(sampled_pairs)
            sampled_net_successes += successes_b - successes_a
        bootstrap_estimates.append(sum(category_samples) / len(category_samples))
        pooled_bootstrap_estimates.append(sampled_net_successes / sampled_pair_count)

    valid_pair_count = coverage["valid_paired_scenario_count"]

    return {
        "policy_a": policy_a,
        "policy_b": policy_b,
        "difference_definition": "success_rate(policy_b) - success_rate(policy_a)",
        "point_estimate": estimate,
        "point_estimate_weighting": "equal_category_weight",
        "pooled_valid_pair_contrast": {
            "point_estimate": sum(category_net_successes.values()) / valid_pair_count,
            "weighting": "equal_valid_scenario_pair_weight",
            "cluster_bootstrap_ci95": [
                _percentile(pooled_bootstrap_estimates, 0.025),
                _percentile(pooled_bootstrap_estimates, 0.975),
            ],
        },
        "category_success_rate_differences": category_differences,
        "cluster_bootstrap_ci95": [
            _percentile(bootstrap_estimates, 0.025),
            _percentile(bootstrap_estimates, 0.975),
        ],
        "cluster_unit": "world_sha256",
        "categories_equal_weight": True,
        **coverage,
        "bootstrap_resamples": resamples,
        "bootstrap_seed": seed,
        "interval_caveat": "few world clusters can make the interval unstable; report cluster counts",
    }


def aggregate_episodes(episodes: Iterable[Mapping[str, Any]]) -> dict[str, Any]:
    """Return deterministic per-policy and per-category episode aggregates.

    Infrastructure failures remain in attempted counts and their own rate, but
    are excluded from navigation outcome denominators. Safety aborts remain
    valid outcomes. SPL is averaged only where a feasible reference path was
    supplied, and its coverage is reported explicitly.
    """
    validated: list[dict[str, Any]] = []
    seen: set[tuple[str, str]] = set()
    for index, raw in enumerate(episodes):
        if not isinstance(raw, Mapping):
            raise ValueError(f"episode at index {index} must be a mapping")
        row = _validate_record(raw)
        identity = (row["policy"], row["episode_id"])
        if identity in seen:
            raise ValueError(f"duplicate episode_id for policy: {identity[0]}/{identity[1]}")
        seen.add(identity)
        validated.append(row)

    buckets: dict[tuple[str, str | None], list[dict[str, Any]]] = defaultdict(list)
    policies = sorted({row["policy"] for row in validated})
    for row in validated:
        buckets[(row["policy"], None)].append(row)
        buckets[(row["policy"], row["category"])].append(row)

    aggregates = [
        {
            "policy": policy,
            "category": category,
            **_summarise(buckets[(policy, category)]),
        }
        for policy, category in sorted(
            buckets,
            key=lambda item: (item[0], "" if item[1] is None else item[1]),
        )
    ]
    return {"contract_status": "working_protocol_unratified", "attempted_episode_count": len(validated), "aggregates": aggregates}

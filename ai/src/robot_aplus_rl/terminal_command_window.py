"""Offline checks for the simulation-clock terminal command drain."""
from __future__ import annotations
from bisect import bisect_right
import json
import math


_TERMINAL_EVENTS = {
    "scheduled_simulation_stop_accepted",
    "terminal_cutoff_confirmed",
    "scheduled_simulation_stop_latched",
    "timer_end",
    "cmd_vel_publish_call",
}


def _validate_trace_record(record, boot, pid, *, supervisor):
    source_boot = record.get("emitter_boot_id" if supervisor else "boot_id")
    stamp = record.get("monotonic_ns")
    if (record.get("clock") != "CLOCK_MONOTONIC" or source_boot != boot
            or type(stamp) is not int or stamp <= 0):
        raise ValueError("trace clocks or boots are not comparable")
    if (supervisor and record.get("emitter_pid") != pid
            or (not supervisor or record.get("event") != "downstream_status")
            and record.get("pid") != pid):
        raise ValueError("trace process identity changed")


def read_terminal_supervisor_events(path, metadata):
    """Validate each complete row and retain only the terminal checks' inputs."""
    records = []
    with path.open(encoding="utf-8") as stream:
        for line in stream:
            if not line.endswith("\n"):
                break  # The asynchronous writer may be appending the last row.
            record = json.loads(line)
            if not isinstance(record, dict):
                raise ValueError("supervisor trace row is not a JSON object")
            _validate_trace_record(
                record, metadata["boot_id"], metadata["supervisor_pid"], supervisor=True)
            event = record.get("event")
            if event == "cmd_vel_publish_call" and not (
                record.get("linear_x") or record.get("angular_z")
            ):
                continue
            if event in _TERMINAL_EVENTS:
                records.append(record)
    return records


def verify_terminal_drain(metadata, supervisor_events, watchdog_events, ground, clocks):
    """Validate source publications and measured clock margin; no payload matching."""
    def require(condition, reason):
        if not condition:
            raise ValueError(reason)
    cutoff = metadata["command_cutoff_sim_ns"]
    hard = metadata["native_timeout_sim_ns"]
    margin = hard - cutoff
    require(margin > 0, "invalid terminal drain margin")
    require(type(metadata.get("native_arm_sim_ns")) is int
            and metadata["native_arm_sim_ns"] >= 0
            and type(cutoff) is int and type(hard) is int
            and metadata.get("goal_hold_margin_sim_ns") == 1_000_000_000
            and hard == metadata["native_arm_sim_ns"] + 120_000_000_000
            and cutoff == hard - 1_000_000_000,
            "terminal drain changed the frozen120s timeout or1s goal-hold margin")
    owner = metadata["supervisor_pid"]
    boot = metadata["boot_id"]
    for record in supervisor_events:
        _validate_trace_record(record, boot, owner, supervisor=True)
    for record in watchdog_events:
        _validate_trace_record(record, boot, metadata["watchdog_pid"], supervisor=False)
    armed = [r for r in watchdog_events if r.get("event") == "armed"]
    require(len(armed) == 1 and armed[0].get("state") == "armed"
            and armed[0].get("pid") == metadata["watchdog_pid"]
            and armed[0].get("epoch") == metadata["watchdog_epoch"]
            and armed[0].get("sim_ns") == metadata["native_arm_sim_ns"],
            "terminal drain has no matching authoritative native arm origin")
    accepted = [r for r in supervisor_events if r.get("event") == "scheduled_simulation_stop_accepted"]
    latched = [r for r in supervisor_events if r.get("event") == "scheduled_simulation_stop_latched"]
    confirmed = [r for r in supervisor_events if r.get("event") == "terminal_cutoff_confirmed"]
    require(len(accepted) == len(confirmed) == len(latched) == 1, "missing or duplicate terminal drain transitions")
    require(type(metadata.get("supervisor_clock_epoch")) is int,
            "missing supervisor epoch association")
    for record in accepted + confirmed + latched:
        require(record.get("pid") == owner and record.get("boot_id") == boot
                and record.get("simulation_deadline_ns") == cutoff
                and record.get("epoch") == metadata["supervisor_clock_epoch"],
                "terminal drain transition identity mismatch")
    latch = latched[0]
    require(armed[0]["monotonic_ns"] < accepted[0]["monotonic_ns"],
            "terminal cutoff acceptance preceded native arm")
    require(accepted[0]["monotonic_ns"] < confirmed[0]["monotonic_ns"] < latch["monotonic_ns"],
            "terminal confirmation ordering is invalid")
    require(latch.get("clock_valid") is True
            and latch.get("epoch") == accepted[0].get("epoch")
            and type(latch.get("simulation_time_ns")) is int
            and cutoff <= latch["simulation_time_ns"] < hard,
            "terminal drain missed its simulation cutoff region")
    for record in supervisor_events:
        if record.get("event") == "cmd_vel_publish_call" and (record.get("linear_x") or record.get("angular_z")):
            require(record.get("boot_id") == boot and record.get("pid") == owner,
                    "command publication identity mismatch")
            require(confirmed[0]["monotonic_ns"] < record["monotonic_ns"] < latch["monotonic_ns"],
                    "nonzero publication outside the acknowledged command window")
    timeouts = [r for r in watchdog_events if r.get("event") == "episode_timeout"]
    require(len(timeouts) == 1, "native timeout is missing or duplicated")
    timeout = timeouts[0]
    require(timeout.get("boot_id") == boot and timeout.get("state") == "episode_timeout"
            and timeout.get("pid") == metadata["watchdog_pid"]
            and timeout.get("epoch") == metadata["watchdog_epoch"]
            and timeout.get("sim_ns", -1) >= hard,
            "native timeout identity or simulation deadline mismatch")
    require(accepted[0]["monotonic_ns"] < latch["monotonic_ns"] < timeout["monotonic_ns"],
            "publisher drain did not precede native timeout")
    require(not any(r.get("event", "").startswith("scheduled_stop") for r in watchdog_events),
            "downstream scheduled stop replaced the native episode timer")
    require(not any(r.get("event") == "lease_refresh"
                    and r.get("monotonic_ns", 0) >= timeout["monotonic_ns"] for r in watchdog_events),
            "native timeout lease was refreshed after terminal latch")
    refreshes = [r["monotonic_ns"] for r in watchdog_events
                 if r.get("event") == "lease_refresh"
                 and latch["monotonic_ns"] <= r["monotonic_ns"] < timeout["monotonic_ns"]]
    require(len(refreshes) >= 2, "continuing downstream lease refresh is unobserved")
    require(all(b >= a for a, b in zip(refreshes, refreshes[1:])),
            "downstream lease refresh order is invalid")
    lease_edges = [latch["monotonic_ns"], *refreshes, timeout["monotonic_ns"]]
    max_lease_gap = max(b-a for a,b in zip(lease_edges, lease_edges[1:]))
    require(max_lease_gap <= 300_000_000,
            "terminal drain has an unverified or expired300ms lease interval")
    ground_wall = [r["source_wall_s"] for r in ground]
    require(all(math.isfinite(v) for v in ground_wall)
            and all(b >= a for a,b in zip(ground_wall, ground_wall[1:])),
            "downstream source status order is invalid")
    first_zero = None
    for item in ground:
        stamp = round(item["source_wall_s"] * 1e9)
        if latch["monotonic_ns"] <= stamp < timeout["monotonic_ns"]:
            sim_ns = round(item["sim_time_s"] * 1e9)
            if item["state"] == "episode_timeout":
                # Status wall= samples now at PreUpdate entry; Trace() samples
                # CLOCK_MONOTONIC later in the SAME update before state is set.
                # Classify this terminal batch by authoritative simulation time,
                # never by an invented wall-time epsilon or receipt ordering.
                require(sim_ns == timeout["sim_ns"] and sim_ns >= hard
                        and item["wheel_targets_zero"],
                        "terminal source status is early or inconsistent with native timeout")
                continue
            require(item["state"] == "leased" and sim_ns < hard,
                    "downstream failed to remain leased during terminal drain")
            if item["wheel_targets_zero"]:
                first_zero = stamp if first_zero is None else first_zero
            if first_zero is not None:
                require(item["wheel_targets_zero"], "downstream reactivated after terminal zero")
    require(first_zero is not None, "no downstream zero was observed before native timeout")
    # Align each native status with the latest causally prior ROS clock receipt.
    # This is an observed clock-skew bound, not a transport latency estimate.
    require(len(clocks) >= 2, "insufficient ROS clock evidence")
    wall = [r[0] for r in clocks]
    require(all(math.isfinite(v) for r in clocks for v in r), "invalid ROS clock data")
    require(all(b >= a for a, b in zip(wall, wall[1:])), "clock receipt order is invalid")
    clock_sim = [round(r[1]*1e9) for r in clocks]
    require(all(b >= a for a, b in zip(clock_sim, clock_sim[1:])),
            "ROS simulation clock rewound across an epoch boundary")
    tick_sim = [round(r["sim_time"] * 1e9) for r in supervisor_events
                if r.get("event") == "timer_end" and r.get("sim_time") is not None
                and accepted[0]["monotonic_ns"] <= r.get("monotonic_ns", 0) <= timeout["monotonic_ns"]]
    require(len(tick_sim) >= 2, "insufficient supervisor clock evidence")
    gaps = [b-a for a,b in zip(tick_sim,tick_sim[1:])]
    require(all(v >= 0 for v in gaps), "supervisor clock rewound during the episode")
    skew = []
    for item in ground:
        stamp = round(item["source_wall_s"] * 1e9)
        if accepted[0]["monotonic_ns"] <= stamp <= timeout["monotonic_ns"]:
            index = bisect_right(wall, item["source_wall_s"]) - 1
            require(index >= 0, "native status has no prior ROS clock observation")
            skew.append(abs(round(item["sim_time_s"] * 1e9) - round(clocks[index][1] * 1e9)))
    require(bool(skew), "no aligned native/ROS clock samples")
    measured_budget = max(skew) + max(gaps)
    require(measured_budget < margin, "measured clock skew and timer gap consume terminal margin")
    return dict(result="PASS", accepted_monotonic_ns=accepted[0]["monotonic_ns"],
                confirmed_monotonic_ns=confirmed[0]["monotonic_ns"],
                latched_monotonic_ns=latch["monotonic_ns"],
                first_downstream_zero_monotonic_ns=first_zero,
                native_timeout_monotonic_ns=timeout["monotonic_ns"],
                command_cutoff_sim_ns=cutoff, native_timeout_sim_ns=hard,
                max_observed_clock_skew_sim_ns=max(skew),
                max_supervisor_tick_sim_gap_ns=max(gaps),
                margin_sim_ns=margin, measured_clock_budget_sim_ns=measured_budget,
                drain_lease_refresh_count=len(refreshes),
                max_drain_lease_refresh_gap_wall_ns=max_lease_gap,
                clock_alignment="latest ROS receipt at or before native status source wall time")

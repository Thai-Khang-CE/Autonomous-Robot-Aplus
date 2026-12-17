#!/usr/bin/env python3
"""Sequential, append-only executor for a frozen Stage C held-out benchmark plan."""
from __future__ import annotations
import argparse,json,math,os,signal,subprocess,sys,time
import fcntl
import shutil
from hashlib import sha256
from pathlib import Path
ROOT=Path(__file__).resolve().parents[2]
sys.path.insert(0,str(ROOT/"ai/src"))
from robot_aplus_rl.navigation_benchmark_plan import (
    BenchmarkPlanError,frozen_lifecycle_requirements,load_benchmark_plan,
    QUALIFIED_C2_POLICY_RUNTIME_PROFILE,require_frozen_motion_authorization,
    sha256_file,validate_plan_current,
)
from robot_aplus_rl.navigation_benchmark_ledger import (
    LedgerError,append_attempt_event,pending_plan_entries,read_attempt_ledger,
)

def _method_for_result(result:dict)->str:
    value=result.get("navigation_method")
    if value is None:
        policy=result.get("policy")
        value=policy.get("algorithm") if isinstance(policy,dict) else policy
    return str(value).strip().lower()

def _classify_attempt(result_status:str|None,outcome:str|None,
                      watchdog_expirations:int|None)->tuple[str,str|None,bool]:
    """Accept frozen episode outcomes; reject runner and watchdog failures separately."""
    if result_status != "PASS":
        return "FAIL", "runner_result_not_PASS", True
    if watchdog_expirations is None:
        return "FAIL", "missing_or_invalid_watchdog_trace", True
    if watchdog_expirations > 0:
        return "FAIL", "watchdog_expiration_requires_review", True
    # The frozen metric contract counts safety_abort as an observed episode outcome.
    if outcome not in ("success", "collision", "timeout", "safety_abort"):
        return "FAIL", "missing_or_invalid_navigation_outcome", True
    return "PASS", None, False

def _finalize_attempt_classification(status:str,reason:str|None,
                                     result_status:str|None,outcome:str|None,
                                     watchdog_expirations:int|None)->tuple[str,str|None,bool]:
    """Require review for every runner failure while preserving valid nav outcomes."""
    if status != "PASS":
        return status, reason, True
    return _classify_attempt(result_status,outcome,watchdog_expirations)

def _command(plan:dict,entry:dict,run_dir:Path)->list[str]:
    root=Path(plan["workspace_root"])
    method=entry["method"]
    if method == "nav2":
        params_key, params_option = "nav2_params", "--nav2-params"
    elif method == "sac" and plan.get("methods") == ["nav2", "sac"]:
        params_key, params_option = "nav2_params", "--localization-params"
    elif method in {"ppo", "sac"}:
        params_key, params_option = "localization_params", "--localization-params"
    else:
        raise BenchmarkPlanError(f"unsupported held-out method: {method}")
    params_path = plan.get("config_paths", {}).get(params_key)
    if not isinstance(params_path, str) or not params_path:
        raise BenchmarkPlanError(f"held-out {method} entry lacks frozen {params_key}")
    cmd=[sys.executable,str(root/"ai/scripts/verify_navigation_safety.py"),
        "--manifest",plan["config_paths"]["scenario_manifest"],
        "--scenario-id",entry["scenario_id"],"--output",str(run_dir),
        "--qualification-scan-hz","30","--benchmark-navigation","--navigation-episode",
        "--episode-timeout-sim-s","120",params_option,params_path,
        "--benchmark-plan",str(Path(plan["_plan_path"]).resolve()),
        "--benchmark-entry-id",entry["entry_id"]]
    if method=="nav2":
        cmd += ["--navigation-method","nav2",
            "--policy-max-linear-mps","0.07","--policy-max-angular-radps","0.15",
            "--nav2-composed","--retain-nav2-behavior-plugins"]
        if plan.get("methods") == ["nav2", "sac"]:
            cmd += ["--software-render-threads", "2"]
    else:
        checkpoint=plan["checkpoints"][method]
        cmd += ["--algorithm",method,"--checkpoint",checkpoint["path"],
            "--expected-sha256",checkpoint["sha256"],
            "--policy-max-linear-mps","0.07","--policy-max-angular-radps","0.15",
            "--amcl-goal-assistance-enabled"]
        profile = plan.get("policy_runtime_profile")
        if profile:
            if profile["nav2_composed"]:
                cmd.append("--nav2-composed")
            cmd += [
                "--software-render-threads", str(profile["software_render_threads"]),
                "--policy-goal-approach-tolerance-m", str(profile["policy_goal_approach_tolerance_m"]),
            ]
    return cmd

def _terminate_runner(process:subprocess.Popen,grace_s:float)->int:
    if process.poll() is not None: return process.returncode
    process.send_signal(signal.SIGINT)
    try: return process.wait(timeout=grace_s)
    except subprocess.TimeoutExpired: pass
    process.send_signal(signal.SIGTERM)
    try: return process.wait(timeout=10)
    except subprocess.TimeoutExpired: pass
    process.send_signal(signal.SIGKILL)
    return process.wait()

def execute_plan(plan_path:Path,*,workspace_root:Path,max_episodes:int|None,
                 external_timeout_s:float,dry_run:bool,confirm_motion:bool,
                 min_evidence_free_bytes: int | None = None,
                 evidence_backing_volume: Path | None = None,
                 archive_passed_attempts: bool = False,
                 archive_xz_preset: int = 1) -> dict:
    if min_evidence_free_bytes is not None and min_evidence_free_bytes <= 0:
        raise BenchmarkPlanError("minimum evidence free bytes must be positive")
    if evidence_backing_volume is not None and min_evidence_free_bytes is None:
        raise BenchmarkPlanError("a backing volume requires a minimum evidence free-space budget")
    storage_options = {}
    if min_evidence_free_bytes is not None:
        storage_options = {
            "min_evidence_free_bytes": min_evidence_free_bytes,
            "evidence_backing_volume": evidence_backing_volume,
        }
    plan=load_benchmark_plan(plan_path)
    root=workspace_root.resolve()
    validate_plan_current(plan,root)
    if plan["protocol_status"]!="user_authorized_working_protocol":
        raise BenchmarkPlanError("plan is not user-authorized")
    if not math.isfinite(external_timeout_s) or external_timeout_s<=0:
        raise BenchmarkPlanError("external wall timeout must be finite and positive")
    if not dry_run:
        if not confirm_motion:
            raise BenchmarkPlanError("held-out motion requires --confirm-held-out-motion")
        require_frozen_motion_authorization(plan)
        source_deadline_ns = (plan.get("policy_runtime_profile") or {}).get("command_source_deadline_ns")
        expected_source_deadline = str(source_deadline_ns) if source_deadline_ns is not None else None
        if os.environ.get("ROBOT_APLUS_SOURCE_DEADLINE_NS") != expected_source_deadline:
            raise BenchmarkPlanError("command source deadline environment differs from the frozen plan")
        if source_deadline_ns is not None and (
            plan.get("methods") not in (["ppo", "sac"], ["nav2", "sac"])
            or plan.get("policy_runtime_profile") != QUALIFIED_C2_POLICY_RUNTIME_PROFILE
        ):
            raise BenchmarkPlanError(
                "stamped held-out execution requires the exact C1-qualified PPO/SAC profile"
            )
    if not os.environ.get("ROS_DISTRO","").startswith("jazzy"):
        raise BenchmarkPlanError("source ROS 2 Jazzy before executing the held-out schedule")
    if float(plan["acceptance_limits"]["watchdog_timeout_s"])!=0.3 or float(plan["acceptance_limits"]["emergency_stop_wall_s"])!=0.85:
        raise BenchmarkPlanError("safety limits differ from the immutable working protocol")
    # All plans in this workspace share the same simulation runtime and capacity.
    # Pass the lock descriptor to the verifier so an orphaned verifier keeps it
    # held if the launcher exits unexpectedly.
    lock_path = root / "ai/evidence/.navigation-benchmark-runtime.lock"
    if dry_run:
        return _execute_entries(plan_path, plan, root, max_episodes, external_timeout_s, True,
                                archive_passed_attempts=archive_passed_attempts,
                                archive_xz_preset=archive_xz_preset, **storage_options)
    with lock_path.open("a") as lock_file:
        try:
            fcntl.flock(lock_file, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError as exc:
            raise LedgerError("another benchmark executor owns this workspace runtime") from exc
        return _execute_entries(plan_path, plan, root, max_episodes, external_timeout_s,
                                False, lock_fd=lock_file.fileno(),
                                archive_passed_attempts=archive_passed_attempts,
                                archive_xz_preset=archive_xz_preset, **storage_options)


def _hash_regular_tree(root: Path) -> dict[str, str]:
    """Hash every regular file in a canonical attempt tree without following links."""
    import stat

    root = root.resolve(strict=True)
    hashes = {}
    for directory, dirs, names in os.walk(root, followlinks=False):
        dirs.sort()
        for name in dirs:
            if not stat.S_ISDIR((Path(directory) / name).lstat().st_mode):
                raise LedgerError("attempt evidence contains a non-directory entry")
        for name in sorted(names):
            path = Path(directory) / name
            before = path.lstat()
            if not stat.S_ISREG(before.st_mode):
                raise LedgerError("attempt evidence contains a non-regular file")
            digest = sha256()
            with path.open("rb") as stream:
                opened = os.fstat(stream.fileno())
                if (opened.st_dev, opened.st_ino) != (before.st_dev, before.st_ino):
                    raise LedgerError("attempt evidence changed before hashing")
                while chunk := stream.read(1 << 20):
                    digest.update(chunk)
                after = os.fstat(stream.fileno())
            if (opened.st_size, opened.st_ctime_ns) != (after.st_size, after.st_ctime_ns):
                raise LedgerError("attempt evidence changed while hashing")
            hashes[path.relative_to(root).as_posix()] = digest.hexdigest()
    return hashes


def _verify_archived_state(entry_id: str, state: dict, output_root: Path) -> None:
    from robot_aplus_rl.benchmark_archive_verification import verify_attempt_archive

    event = state.get("archive")
    if not event:
        return
    receipt = event.get("payload", {})
    expected_path = f"attempt_archives/{entry_id}.tar.xz"
    if receipt.get("archive_path") != expected_path:
        raise LedgerError(f"archive path differs from the canonical plan-local location: {entry_id}")
    archive = output_root / expected_path
    if (archive.is_symlink() or not archive.is_file()
            or not archive.resolve().is_relative_to(output_root.resolve())
            or archive.stat().st_size != receipt.get("archive_bytes")
            or sha256_file(archive) != receipt.get("archive_sha256")):
        raise LedgerError(f"archived evidence file is absent or changed: {entry_id}")
    try:
        verify_attempt_archive(
            archive, receipt["archive_member_sha256"], max_members=256,
            max_payload_bytes=256_000_000, max_decoded_bytes=258_000_000,
            exact_members=True,
        )
    except (OSError, ValueError, KeyError) as exc:
        raise LedgerError(f"archived evidence failed verification: {entry_id}: {exc}") from exc


def _archive_and_prune_pass(
    plan_path: Path, plan: dict, entry_id: str, attempts_root: Path, preset: int = 1
) -> dict:
    """Losslessly archive one valid PASS, attest it in the ledger, then remove its raw duplicate."""
    from robot_aplus_rl.benchmark_archive_publication import pack
    from robot_aplus_rl.benchmark_archive_verification import verify_attempt_archive

    output_root = plan_path.resolve(strict=True).parent
    attempts_root = attempts_root.resolve(strict=True)
    source = attempts_root / entry_id
    archive_root = output_root / "attempt_archives"
    if (Path(entry_id).name != entry_id or entry_id in {"", ".", ".."}
            or attempts_root.name != "attempts" or attempts_root.resolve() != attempts_root
            or source.resolve(strict=True) != source or source.is_symlink() or not source.is_dir()):
        raise LedgerError("noncanonical attempt path prevents evidence archival")
    archive_root.mkdir(mode=0o700, exist_ok=True)
    if archive_root.resolve() != archive_root or archive_root.is_symlink():
        raise LedgerError("attempt archives must use the canonical plan-local directory")

    packed = pack(
        output_root, plan["plan_sha256"], entry_id, archive_root,
        max_members=256, max_payload_bytes=256_000_000,
        max_decoded_bytes=258_000_000, preset=preset,
    )
    archive = archive_root / f"{entry_id}.tar.xz"
    archive_members = packed["archive_member_sha256"]
    if (packed["archive"] != str(archive) or archive.is_symlink()
            or not archive.is_file() or archive.stat().st_size != packed["archive_bytes"]
            or sha256_file(archive) != packed["archive_sha256"]
            or _hash_regular_tree(source) != archive_members):
        raise LedgerError("attempt changed or archive identity failed before pruning")
    verify_attempt_archive(
        archive, archive_members, max_members=256,
        max_payload_bytes=256_000_000, max_decoded_bytes=258_000_000,
        exact_members=True,
    )
    ledger_path = output_root / "attempts.jsonl"
    state = read_attempt_ledger(ledger_path, plan["plan_sha256"])["states"].get(entry_id, {})
    finish_payload = state.get("finish", {}).get("payload", {})
    if finish_payload.get("result_status") != "PASS":
        raise LedgerError("only a verified PASS attempt may be pruned")
    receipt = {
        "archive_path": archive.relative_to(output_root).as_posix(),
        "archive_sha256": packed["archive_sha256"],
        "archive_bytes": packed["archive_bytes"],
        "archive_member_sha256": archive_members,
        "source_evidence_sha256": finish_payload.get("evidence_sha256"),
        "all_member_hashes_verified": True,
    }
    append_attempt_event(
        ledger_path, plan["plan_sha256"], entry_id, "evidence_archived", receipt
    )
    _verify_archived_state(
        entry_id, read_attempt_ledger(ledger_path, plan["plan_sha256"])["states"][entry_id],
        output_root,
    )
    if _hash_regular_tree(source) != archive_members:
        raise LedgerError("raw attempt changed after archive attestation; source retained")
    shutil.rmtree(source)
    fd = os.open(attempts_root, os.O_DIRECTORY)
    try:
        os.fsync(fd)
    finally:
        os.close(fd)
    return {
        "archive_path": receipt["archive_path"],
        "archive_sha256": receipt["archive_sha256"],
        "archive_bytes": receipt["archive_bytes"],
        "raw_bytes_removed": packed.get("payload_bytes", 0),
        "all_member_hashes_verified": True,
    }


def _verify_resumable_result_files(ledger: dict, attempts_root: Path, logs_root: Path) -> None:
    """Verify the recorded local evidence before launching a new episode."""
    for entry_id, state in ledger["states"].items():
        if not state["finished"]:
            continue
        payload = state["finish"]["payload"]
        _verify_archived_state(entry_id, state, attempts_root.parent)
        result = attempts_root / entry_id / "result.json"
        if os.path.lexists(result.parent):
            # An existing raw directory is authoritative. Corruption cannot
            # be hidden by supplying a parallel archive.
            if (not result.resolve().is_relative_to(attempts_root.resolve())
                    or payload.get("run_directory") != str(result.parent)
                    or not result.is_file()
                    or sha256_file(result) != payload.get("result_json_sha256")):
                raise LedgerError(f"prior PASS result is absent or changed; cannot resume: {entry_id}")
            evidence = payload.get("evidence_sha256")
            if "evidence_sha256" in payload and (
                not isinstance(evidence, dict)
                or evidence.get("result.json") != payload["result_json_sha256"]
                or not _evidence_matches(result.parent, evidence)
            ):
                raise LedgerError(f"prior PASS episode evidence is absent or changed; cannot resume: {entry_id}")
            if state.get("archived") and (
                _hash_regular_tree(result.parent)
                != state["archive"]["payload"].get("archive_member_sha256")
            ):
                raise LedgerError(f"raw episode differs from its archive receipt: {entry_id}")
        else:
            if not state.get("archived"):
                raise LedgerError(f"raw PASS evidence is missing without a ledger archive receipt: {entry_id}")
            from robot_aplus_rl.benchmark_archive_verification import verify_attempt_archive
            archive = attempts_root.parent / "attempt_archives" / (entry_id + ".tar.xz")
            evidence = payload.get("evidence_sha256")
            if not os.path.lexists(archive):
                raise LedgerError(f"prior PASS result is absent or changed; cannot resume: {entry_id}")
            if (
                not result.resolve().is_relative_to(attempts_root.resolve())
                or payload.get("result_status") != "PASS"
                or payload.get("run_directory") != str(result.parent)
                or not isinstance(evidence, dict)
                or not evidence.get("result.json")
                or evidence.get("result.json") != payload.get("result_json_sha256")
                or archive.parent.resolve() != archive.parent
                or not archive.is_file()
                or archive.is_symlink()
                or not archive.resolve().is_relative_to(attempts_root.parent.resolve())
            ):
                raise LedgerError(f"archive lacks matching prior PASS identity: {entry_id}")
            try:
                verify_attempt_archive(archive, evidence, max_members=256, max_payload_bytes=256_000_000,
                                       max_decoded_bytes=258_000_000)
            except (OSError, ValueError) as exc:
                raise LedgerError(f"invalid prior PASS archive: {entry_id}: {exc}") from exc
        if "launcher_log_sha256" in payload:
            log = logs_root / (entry_id + ".log")
            if (payload.get("launcher_log") != str(log)
                    or not log.resolve().is_relative_to(logs_root.resolve())
                    or not log.is_file()
                    or sha256_file(log) != payload["launcher_log_sha256"]):
                raise LedgerError(f"prior PASS launcher log is absent or changed; cannot resume: {entry_id}")


def _evidence_matches(run_dir: Path, hashes: dict[str, str]) -> bool:
    root = run_dir.resolve()
    for name, expected in hashes.items():
        path = run_dir / name
        if (Path(name).name != name or not path.resolve().is_relative_to(root)
                or not path.is_file() or sha256_file(path) != expected):
            return False
    return True


def _require_unused_attempt_paths(attempts_root: Path, logs_root: Path,
                                  entry_id: str) -> None:
    if (os.path.lexists(attempts_root / entry_id)
            or os.path.lexists(logs_root / (entry_id + ".log"))
            or os.path.lexists(attempts_root.parent / "attempt_archives" / (entry_id + ".tar.xz"))):
        raise LedgerError(f"output already exists; retry/overwrite prohibited: {entry_id}")


def _check_evidence_capacity(paths: tuple[Path, ...], minimum: int) -> dict[str, int]:
    """Check allocation headroom on existing output and backing filesystems."""
    observed = {}
    for path in dict.fromkeys(paths):
        available = shutil.disk_usage(path).free
        if available < minimum:
            raise LedgerError(
                f"evidence storage below requested minimum at {path} "
                f"({available} available bytes, {minimum} required)"
            )
        observed[str(path)] = available
    return observed


def _execute_entries(plan_path: Path, plan: dict, root: Path, max_episodes: int | None,
                     external_timeout_s: float, dry_run: bool,
                     *, lock_fd: int | None = None, min_evidence_free_bytes: int | None = None,
                     evidence_backing_volume: Path | None = None,
                     archive_passed_attempts: bool = False, archive_xz_preset: int = 1) -> dict:
    output_root = plan_path.resolve().parent
    attempts_root = output_root / "attempts"
    logs_root = output_root / "launcher_logs"
    ledger_path = output_root / "attempts.jsonl"
    ledger = read_attempt_ledger(ledger_path, plan["plan_sha256"])
    pending = pending_plan_entries(plan, ledger)
    _verify_resumable_result_files(ledger, attempts_root, logs_root)
    # Detect outputs without ledger entries across the whole schedule before
    # running even a limited batch.
    for entry in pending:
        _require_unused_attempt_paths(attempts_root, logs_root, entry["entry_id"])
    capacity_paths = (output_root,) + tuple(
        path for path in (attempts_root, logs_root) if path.exists()
    )
    if evidence_backing_volume is not None:
        backing = evidence_backing_volume.resolve(strict=True)
        if not backing.is_dir() or not backing.is_mount():
            raise LedgerError(f"evidence backing volume is not mounted: {backing}")
        capacity_paths += (backing,)
    dry_run_storage = {}
    if min_evidence_free_bytes is not None and pending:
        observed = _check_evidence_capacity(capacity_paths, min_evidence_free_bytes)
        if dry_run:
            dry_run_storage["evidence_storage"] = {
                "minimum_free_bytes": min_evidence_free_bytes,
                "observed_free_bytes": observed,
            }
    runtime_dependencies = None
    if not dry_run:
        from robot_aplus_rl.nav2_runtime_dependencies import verify_navigation_runtime_dependencies
        runtime_dependencies = verify_navigation_runtime_dependencies(
            frozen_lifecycle_requirements(plan, root))
        attempts_root.mkdir(mode=0o700, exist_ok=True)
        logs_root.mkdir(mode=0o700, exist_ok=True)
    if max_episodes is not None: pending=pending[:max_episodes]
    completed=0
    for entry in pending:
        validate_plan_current(plan,root)
        run_dir=attempts_root/entry["entry_id"]
        log_path=logs_root/(entry["entry_id"]+".log")
        _require_unused_attempt_paths(attempts_root, logs_root, entry["entry_id"])
        command=_command({**plan,"_plan_path":str(plan_path.resolve())},entry,run_dir)
        if dry_run:
            print(json.dumps({"entry_id":entry["entry_id"],"scenario_id":entry["scenario_id"],
                "method":entry["method"],"command":command},ensure_ascii=False))
            completed+=1
            continue
        start_payload = {
            "run_directory": str(run_dir), "log_path": str(log_path), "command": command,
            "runtime_dependencies": runtime_dependencies,
        }
        if min_evidence_free_bytes is not None:
            start_payload["evidence_storage"] = {
                "minimum_free_bytes": min_evidence_free_bytes,
                "observed_free_bytes": _check_evidence_capacity(
                    capacity_paths + (attempts_root, logs_root), min_evidence_free_bytes
                ),
            }
        append_attempt_event(
            ledger_path, plan["plan_sha256"], entry["entry_id"], "attempt_started", start_payload
        )
        started=time.monotonic()
        returncode = None
        timed_out = False
        launch_error = None
        interrupted = False
        with log_path.open("xb") as log:
            try:
                process = subprocess.Popen(
                    command, cwd=root, env=os.environ.copy(), stdout=log,
                    stderr=subprocess.STDOUT, start_new_session=True, pass_fds=(lock_fd,),
                )
            except OSError as exc:
                launch_error = {"type": type(exc).__name__, "errno": exc.errno}
                log.write((f"verifier launch failed: {exc}\n").encode("utf-8", errors="replace"))
            else:
                try:
                    returncode = process.wait(timeout=external_timeout_s)
                except subprocess.TimeoutExpired:
                    timed_out = True
                    returncode = _terminate_runner(process, 30)
                except KeyboardInterrupt:
                    interrupted = True
                    returncode = _terminate_runner(process, 30)
            log.flush()
            os.fsync(log.fileno())
        result = None
        result_digest = None
        try:
            result_bytes = (run_dir / "result.json").read_bytes()
            result_digest = sha256(result_bytes).hexdigest()
            result = json.loads(result_bytes.decode("utf-8"))
        except (OSError, UnicodeDecodeError, json.JSONDecodeError):
            pass
        status="PASS";reason=None;requires_review=False
        if launch_error is not None: status="FAIL";reason="verifier_launch_failed"
        elif interrupted: status="FAIL";reason="operator_interrupt";requires_review=True
        elif timed_out: status="FAIL";reason="external_wall_timeout"
        elif returncode!=0: status="FAIL";reason=f"runner_exit_{returncode}"
        elif not isinstance(result,dict): status="FAIL";reason="missing_or_invalid_result_json"
        elif result.get("result")!="PASS": status="FAIL";reason="runner_result_not_PASS"
        elif result.get("scenario_id")!=entry["scenario_id"] or _method_for_result(result)!=entry["method"]:
            status="FAIL";reason="runner_result_identity_mismatch"
        outcome=(result.get("episode",{}).get("outcome") if isinstance(result,dict) and isinstance(result.get("episode"),dict) else None)
        watchdog_expirations = None
        watchdog_digest = None
        try:
            watchdog_bytes = (run_dir / "watchdog.jsonl").read_bytes()
            watchdog_digest = sha256(watchdog_bytes).hexdigest()
            events = [json.loads(line) for line in watchdog_bytes.decode("utf-8").splitlines()
                      if line.strip()]
            if events and all(isinstance(row, dict) and isinstance(row.get("event"), str)
                              for row in events):
                watchdog_expirations = sum(row["event"] == "watchdog_expired" for row in events)
        except (OSError, UnicodeDecodeError, json.JSONDecodeError):
            pass
        result_status=result.get("result") if isinstance(result,dict) else None
        status,reason,requires_review=_finalize_attempt_classification(
            status,reason,result_status,outcome,watchdog_expirations)
        evidence_hashes = None
        if status=="PASS":
            from robot_aplus_rl.benchmark_result_ingestion import ingest_navigation_runs
            try:
                ingested = ingest_navigation_runs([run_dir],workspace_root=root,
                    scenario_manifest=Path(plan["config_paths"]["scenario_manifest"]),
                    policy_manifest=Path(plan["config_paths"]["policy_manifest"]),
                    protocol=Path(plan["config_paths"]["protocol"]),
                    runtime_contract=Path(plan["config_paths"]["runtime_contract"]),
                    expected_split="held_out_test",benchmark_plan_path=plan_path,
                    require_complete_coverage=False)
                receipt, = ingested["receipts"]
                hashes = receipt["evidence_sha256"]
                if (hashes.get("result.json") != result_digest
                        or hashes.get("watchdog.jsonl") != watchdog_digest
                        or not _evidence_matches(run_dir, hashes)):
                    raise ValueError("episode evidence changed during validation")
                evidence_hashes = hashes
            except Exception as exc:
                status="FAIL";reason=f"evidence_validation:{type(exc).__name__}:{exc}"
        if status != "PASS":
            requires_review = True
        elapsed=time.monotonic()-started
        finish_payload={"result_status":status,"reason":reason,"runner_returncode":returncode,
            "timed_out":timed_out,"outcome":outcome,"watchdog_expirations":watchdog_expirations,
            "run_directory":str(run_dir),"launcher_log":str(log_path),
            "launcher_log_sha256":sha256_file(log_path),"elapsed_wall_s":elapsed,
            "result_json_sha256":result_digest,"watchdog_jsonl_sha256":watchdog_digest,
            "requires_review":requires_review,
            "runner_result_status":result.get("result") if isinstance(result,dict) else None}
        if launch_error is not None:
            finish_payload["launch_error"] = launch_error
        if evidence_hashes is not None:
            finish_payload["evidence_sha256"] = evidence_hashes
        append_attempt_event(ledger_path,plan["plan_sha256"],entry["entry_id"],"attempt_finished",finish_payload)
        archive_receipt = None
        if status == "PASS" and archive_passed_attempts:
            archive_receipt = _archive_and_prune_pass(
                plan_path, plan, entry["entry_id"], attempts_root, archive_xz_preset
            )
        completed+=1
        print(json.dumps({"entry_id":entry["entry_id"],**finish_payload,
                          "evidence_archive":archive_receipt},ensure_ascii=False),flush=True)
        if interrupted:
            raise KeyboardInterrupt
        if status!="PASS":
            raise LedgerError(f"stopping after first failed or safety-gated entry {entry['entry_id']}: {reason}")
    ledger=read_attempt_ledger(ledger_path,plan["plan_sha256"])
    finished=sum(s["finished"] or s.get("adopted",False) for s in ledger["states"].values())
    return {"result":"DRY_RUN" if dry_run else "PASS","dry_run":dry_run,"new_entries_run":0 if dry_run else completed,
        "entries_previewed":completed if dry_run else 0,"finished_entries":finished,
        "total_entries":len(plan["entries"]),"remaining_entries":len(plan["entries"])-finished,
        "plan_sha256":plan["plan_sha256"], "archive_passed_attempts":archive_passed_attempts,
        **dry_run_storage}

def archive_completed_entry(plan_path: Path, root: Path, entry_id: str, preset: int) -> dict:
    """Publish one prior PASS offline under the executor's runtime lock."""
    from robot_aplus_rl.benchmark_archive_publication import pack

    root = root.resolve(strict=True)
    plan_path = plan_path.resolve(strict=True)
    with (root / "ai/evidence/.navigation-benchmark-runtime.lock").open("a") as lock:
        try:
            fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError as error:
            raise LedgerError("another benchmark executor owns this workspace runtime") from error
        plan = load_benchmark_plan(plan_path)
        validate_plan_current(plan, root, compare_source=False)
        if not any(entry["entry_id"] == entry_id for entry in plan["entries"]):
            raise LedgerError(f"entry is not scheduled: {entry_id}")
        archive_root = plan_path.parent / "attempt_archives"
        if archive_root.resolve() != archive_root or archive_root.is_symlink():
            raise LedgerError("attempt archives must use the canonical plan-local directory")
        archive_root.mkdir(mode=0o700, exist_ok=True)
        return pack(plan_path.parent, plan["plan_sha256"], entry_id, archive_root,
                    max_members=256, max_payload_bytes=256_000_000,
                    max_decoded_bytes=258_000_000, preset=preset)


def main()->int:
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--plan",type=Path,required=True)
    parser.add_argument("--workspace-root",type=Path,default=ROOT)
    parser.add_argument("--max-episodes",type=int,help="bounded batch size; omit only for full remaining plan")
    parser.add_argument("--external-timeout-s",type=float,default=600.0)
    parser.add_argument("--dry-run",action="store_true")
    parser.add_argument("--confirm-held-out-motion",action="store_true")
    parser.add_argument("--archive-completed-entry", metavar="ENTRY_ID",
                        help="publish one completed PASS archive offline and retain raw files")
    parser.add_argument("--archive-xz-preset", choices=(1, 3, 6), type=int,
                        help="compression level for offline archive publication")
    parser.add_argument("--archive-passed-attempts", action="store_true",
                        help="verify lossless XZ evidence archives and prune only completed valid PASS raw duplicates")
    parser.add_argument("--min-evidence-free-bytes", type=int,
                        help="check free bytes before each new attempt")
    parser.add_argument("--evidence-backing-volume", type=Path,
                        help="also check a mounted volume backing the evidence filesystem")
    args=parser.parse_args()
    if args.archive_completed_entry is not None:
        if (args.confirm_held_out_motion or args.dry_run or args.max_episodes is not None
                or args.min_evidence_free_bytes is not None
                or args.evidence_backing_volume is not None or args.archive_passed_attempts):
            parser.error("archive publication cannot be combined with execution options")
    elif args.archive_xz_preset is not None and not args.archive_passed_attempts:
        parser.error("--archive-xz-preset requires an archive operation")
    if args.max_episodes is not None and args.max_episodes<=0:
        parser.error("--max-episodes must be positive")
    try:
        if args.archive_completed_entry is not None:
            result = archive_completed_entry(args.plan, args.workspace_root, args.archive_completed_entry,
                                             args.archive_xz_preset or 1)
        else:
            result=execute_plan(args.plan,workspace_root=args.workspace_root,max_episodes=args.max_episodes,
                external_timeout_s=args.external_timeout_s,dry_run=args.dry_run,confirm_motion=args.confirm_held_out_motion,
                min_evidence_free_bytes=args.min_evidence_free_bytes,
                evidence_backing_volume=args.evidence_backing_volume,
                archive_passed_attempts=args.archive_passed_attempts,
                archive_xz_preset=args.archive_xz_preset or 1)
    except (BenchmarkPlanError,LedgerError,OSError,ValueError) as exc:
        print(f"Stage C execution stopped: {exc}",file=sys.stderr);return 2
    print(json.dumps(result,indent=2));return 0

if __name__=="__main__": raise SystemExit(main())

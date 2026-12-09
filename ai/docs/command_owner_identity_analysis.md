# /cmd_vel publisher identity verification

## Direct observation results

The ROS/DDS fixture reproduced _NODE_NAME_UNKNOWN_ on the same GID 010ffb46b50171040000000000001303. The GID appeared at monotonic 9928,594280879 s, the command_safety_supervisor name appeared at 9928,667720886 s. During this 73,440 ms interval the graph had an endpoint but incomplete node metadata. The fixture did not publish Twist. Python child PID 437, start_ticks 992823, Linux boot ea28c212-0d30-44cc-b9fd-3ed571f00fdf. Raw snapshots include topic, type, GID, node/namespace and QoS.

The native publisher GID is read through C APIs rcl_publisher_get_rmw_handle and rmw_get_gid_for_publisher within the process creating the publisher. With rmw_fastrtps_cpp, the 24-byte native GID has 16 identity bytes and 8 zero padding bytes, while the graph provides 16 bytes. The helper checks that the implementation contains fastrtps and the padding is zero, rejecting other representations. Native and graph GIDs match. This is evidence that the specific endpoint belongs to the child created in the fixture, not an inference from publisher count alone. This version has only been verified with the installed RMW Fast RTPS.

The historical scheduling_diagnosis/strict snapshot had one endpoint named unknown while supervisor PID 850 was alive. The new fixture proves delayed metadata is a reproducible mechanism causing unknown. The historical trace lacks native publisher identity, so it cannot definitively establish that the historical endpoint belonged to the supervisor.

## Fail-closed gate fix

The old gate took a single metadata snapshot after the observer saw a zero command. The new gate waits up to 3 s for complete identity, but does not accept unknown for arm. Immediately on publisher creation, the supervisor can write identity evidence to a new file specified by the harness through ROBOT_APLUS_OWNER_IDENTITY. The file contains native GID, PID, /proc start_ticks and boot ID. This is a local diagnostic identity record under the same user, not a defense against malicious processes.

The harness requires a live child, unchanged /proc start_ticks/boot/PID, a fresh identity file matching the process record. The sole endpoint must have the same GID, node command_safety_supervisor, namespace / and geometry_msgs/msg/Twist. Known metadata must be stable for at least 100 ms. A second publisher, different GID or different known node causes immediate rejection. Unknown/missing metadata keeps the gate closed until timeout. Recheck is called immediately before explicit arm. The fix sends no additional candidate command and does not retry arm.

Added command_owner_identity.py, optional identity record in ros_command_supervisor.py and gate in verify_policy_navigation.py. Tests check unknown, rogue name, wrong GID/type/namespace, count other than 1, old process record and disappeared PID. Native/graph fixture PASS. No QoS changes.

## Integration limitations

One strict run was attempted after the fix, but the supervisor failed before publisher creation because the diagnostic ftrace marker was inaccessible to a regular user. This FAIL run is preserved in ai/evidence/owner_identity/strict. The new gate has not reached the accepted state in Gazebo. Stopped after the error, no retry. The direct marker in the supervisor constructor was removed in the final code revision. No integrated preflight on the final revision after marker removal, because only one run was attempted.

The unknown metadata root mechanism has been verified in the fixture. Conditions for proposing 10-run qualification have not been met because integrated preflight and downstream readiness have not been verified. Gate 1 BLOCKED.

## Owner gate integration reverification

The current owner_gate_integration cycle PASS. The real supervisor initializes under user nvviet05, AP_OWNER_MARKER is not used by the constructor. Fixture duplicate/unknown/stale/dead-process rejection PASS. One strict zero-only exit 0, native endpoint GID matches graph, owner metadata stable 598,707 ms, explicit arm accepted at epoch 0 with source status age approximately 7,383 ms. Max lease age 145,170 ms, no expiry, all commands/targets zero. 157 pytest and both ROS builds, syntax/diff checks PASS. This is the current verification after marker removal. Historical integration PermissionError remains FAIL in old evidence. See owner_gate_integration_verification.md and ai/evidence/owner_gate_integration. Ready for review of separate 10-run qualification, motion not yet opened. Historical latency remains UNRESOLVED.

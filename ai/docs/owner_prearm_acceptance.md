# Quyết định owner identity và pre-arm

**Gate 1 BLOCKED.** Owner fixture đã xác minh cơ chế metadata discovery trễ và native GID, nhưng lượt preflight tích hợp FAIL do instrumentation permission trước publisher creation. Điều kiện đề xuất 10-run riêng chưa đạt.

| Kiểm chứng | Kết quả |
|---|---|
| Bảo toàn historical PASS/FAIL và working tree | PASS |
| Unknown node metadata tái hiện rồi trở thành known cùng GID | PASS, 73,440 ms trong fixture |
| Native publisher GID khớp graph trong child được biết trước | PASS |
| Unknown, rogue identity, count/GID/type/namespace sai | PASS offline reject tests |
| Stale PID start/boot và process đã mất | PASS reject tests |
| Endpoint lifecycle fixture | PASS, child exit được ghi, gate tích hợp vẫn cần child poll và start_ticks |
| Controlled local/kernel TID mapping | PASS, 769 -> 18577 |
| Supervisor/bridge actual mapping | BLOCKED, PermissionError ở diagnostic marker |
| Một strict zero-only thử nghiệm | FAIL, không tạo publisher, timeout chờ readiness |
| Fresh downstream + epoch + explicit arm ở bản gate mới | NOT RUN tới trạng thái thành công |
| Final nonzero commands | Không ghi nhận. CSV không có command, supervisor trace rỗng vì constructor fail |
| Pytest trên bản code cuối | PASS, 157 tests, 1 matplotlib warning |
| Hai ROS build | PASS, exit 0 |
| py_compile và diff check | PASS, exit 0 |
| Qualification 10 lượt, PPO/SAC, training, benchmark | NOT RUN |

## Run và môi trường

Evidence ai/evidence/owner_identity. graph_fixture.py dùng isolated ROS_DOMAIN_ID 101 và ROS_AUTOMATIC_DISCOVERY_RANGE LOCALHOST. RMW rmw_fastrtps_cpp, Python 3.12.3, ROS Jazzy và Gazebo Harmonic. run.sh dùng strict domain 102, partition robot_aplus_qualification_latency_strict, source ROS/workspace/bridge diagnostic overlay. Chỉ một strict được thực thi. Script map_capture.py chạy root trước đó với mapping output dir, không thay đổi quyền toàn bộ tracefs.

Raw evidence gồm graph_snapshots.json, fixture_identity.json, fixture_result.json, strict/supervisor.log, probe.log, endpoint_samples.json, clock/scan/watchdog logs, mapping/mapping.trace, mappings.json và mapping_stats.txt. Lỗi native GID symbol lúc probe ban đầu được sửa từ librmw.so sang librmw_implementation.so trước fixture. Sau failure integrated, diagnostic marker trong supervisor bị gỡ. Bản cuối đã chạy 157 pytest, build ROS, syntax/diff checks, nhưng không chạy lại Gazebo.

Identity file là record cục bộ do child ghi, harness kiểm PID/boot/start time/GID và graph node metadata. Không dùng file cũ hay unknown name để thông qua. File identity chưa tồn tại trong strict lỗi vì constructor chưa tới create_publisher. Do đó không tính fixture native GID PASS là integrated preflight PASS.

## Giới hạn và trạng thái Git

Historical publish 318,592 ms và watchdog 304,510 ms vẫn UNRESOLVED. Diagnostic failure lần này không đo được command timing hoặc reset/re-arm. Watchdog 300 ms và stop 0,85 s giữ nguyên. Không tạo commit vì chưa hoàn tất verification tích hợp. Không push, merge, thay main hoặc Overleaf. Exact status và diff summary trong git-status.txt/git-diff-stat.txt, HEAD 8d421dd0944b6ee0d47b216ff4b2f2617ccaa158, branch feat/gazebo-policy-adapter.

## Tái xác minh tích hợp owner gate

Chu kỳ owner_gate_integration hiện tại PASS. Supervisor thật khởi tạo được dưới user nvviet05, AP_OWNER_MARKER không được constructor sử dụng. Fixture duplicate/unknown/stale/dead-process reject PASS. Một strict zero-only exit 0, endpoint native GID khớp graph, owner metadata ổn định 598,707 ms, explicit arm accepted ở epoch 0 với status nguồn tuổi khoảng 7,383 ms. Max lease age 145,170 ms, không expiry, mọi command/target zero. 157 pytest và hai ROS build, syntax/diff checks PASS. Đây là lần xác minh hiện tại sau khi marker được gỡ. Historical integration PermissionError vẫn FAIL trong evidence cũ. Xem owner_gate_integration_verification.md và ai/evidence/owner_gate_integration. Sẵn sàng review qualification 10 lượt riêng, chưa mở motion. Historical latency vẫn UNRESOLVED.

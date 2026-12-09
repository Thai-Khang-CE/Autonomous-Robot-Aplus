# Nav2 — chẩn đoán timestamp và môi trường teardown, 2026-12-09

## Kết quả hiện tại

**Có bằng chứng mới; Gate benchmark vẫn BLOCKED.** Không khởi chạy Gazebo, không phát lệnh actuator và không chạy lại held-out entry.

Hai vấn đề riêng đã được kiểm tra: (1) header timestamp của velocity smoother; (2) việc runtime bỏ sót overlay lifecycle đã từng được kiểm định. Không gộp chúng thành một root cause.

## Timestamp — xác minh node đã cài

Gói đã cài `ros-jazzy-nav2-velocity-smoother` và `ros-jazzy-nav2-collision-monitor` đều phiên bản 1.3.14. Runtime params đặt `stamp_smoothed_velocity_with_smoothing_time: false`, `velocity_timeout: 0.3`.

Đối chiếu upstream tag 1.3.14:
- Velocity smoother sao chép source header stamp vào output khi tùy chọn trên là false. Timestamp output được chọn trước nhánh xử lý velocity timeout.
- Collision monitor truyền header đầu vào tới output.
- Vì vậy nhiều smoothed outputs có cùng source timestamp là hành vi được source hỗ trợ; không phải bằng chứng bridge làm mất message.

Nguồn tham khảo, được tải vào `upstream/` để đối chiếu:
- https://raw.githubusercontent.com/ros-navigation/navigation2/1.3.14/nav2_velocity_smoother/src/velocity_smoother.cpp
- https://raw.githubusercontent.com/ros-navigation/navigation2/1.3.14/nav2_collision_monitor/src/collision_monitor_node.cpp

Fixture mới khởi chạy executable velocity smoother đã cài, ROS domain 231, chỉ zero TwistStamped, input/output riêng `/diagnostic/zero_input` / `/diagnostic/zero_output`, đồng hồ mô phỏng riêng. Không có Gazebo hoặc supervisor/actuator. Gọi configure/activate và deactivate/cleanup rõ ràng.

**PASS:** 6 output zero đều giữ stamp input, tuổi source lớn nhất tại observer 278.797921 ms; process exit 0. Fixture xác nhận cơ chế stamp retention và zero-only operation. Ví dụ cộng thêm 100 ms delivery delay cho output cuối là phép tính giả định được ghi rõ, không phải độ trễ đo được hay tái hiện root cause của run lỗi. Không tuyên bố đo được chính xác source emission → receipt cho raw run cũ.

Run Nav2 lỗi có chuỗi angular 0.12, 0.09, 0.06, 0.03, 0.0; stamp 100.588 s được giữ ở các output kế tiếp. Command cuối zero đến adapter khi sim time 100.904 s, tuổi 316 ms. Adapter từ chối đúng contract. Raw run không thu input/output từng stage controller/smoother/collision monitor, nên chưa định vị được phần 316 ms giữa source age, timer emission và delivery. Không có bằng chứng cho phép đổi stamp thành thời điểm receipt, tự cấp lại freshness hoặc bỏ qua stale zero.

Đây là contract mismatch cần xử lý qua thiết kế stop/freshness đã review, không tự bật stamp rewriting hoặc bỏ qua stale check để tiếp tục benchmark.

## Teardown — tái hiện thiếu overlay

Hồ sơ ngày 7/12 đã xác minh hai lỗi teardown khác nhau: lifecycle callback lifetime (backport Jazzy upstream) và behavior library lifetime. Cấu hình runner vừa rồi giữ behavior libraries nhưng command environment chỉ source Jazzy, bridge và Robot Aplus overlay; không source lifecycle overlay.

Môi trường được dựng lại đúng danh sách overlay đó phân giải `nav2_lifecycle_manager` tới `/opt/ros/jazzy`. Vì không có process maps của Nav2 PID 943 trong run cũ, không tuyên bố đã trực tiếp đo library mapping của process đã mất.

Tái sử dụng nguyên fixture `run_lifecycle_repro.py` / `lifecycle_repro.launch.py` lịch sử, chỉ gồm smoother server và lifecycle manager, không activate, không lệnh vận tốc:
- **Stock package:** lifecycle fixture load thành công, SIGINT vào launch owner, component container PID 501 kết thúc **-11**. Launcher script exit 0 không được hiểu là PASS: log child mới là kết quả teardown.
- **Patched overlay:** cùng fixture, source thêm overlay lifecycle hiện có, domain 230; container PID 552 **thoát sạch 0**, không còn process group member sống.
- A/B này xác nhận gói chuẩn vẫn có failure mode đã biết và overlay còn hoạt động. Không đủ để chứng minh mọi lỗi -11 của full Nav2 stack có cùng nguyên nhân.

Hash library:
- Stock: `55b2b7fa283f485175051db108bbd4f1ad7c176659c6e2c348bdcc7d2439b68b`.
- Patched: `39b0542cdfa64494a324b8d3d572767cc3983fad1442da0c1df255c4cbfc16a5`, khớp receipt 7/12.
- Overlay đã tái sử dụng: `/home/nvviet05/robot_aplus_ws/verification_artifacts/stage_c_nav2_lifecycle_fix_20261207_01/install/local_setup.bash`.

Một attempt fixture dùng domain 233 không khởi tạo được DDS vì FastDDS tính port vượt giới hạn; giữ `patched_lifecycle.log` như tooling FAIL. Lần domain 230 là fixture chẩn đoán không actuator, không phải retry một motion safety test.

Hai attempt setup ban đầu không đến ROS fixture: thiếu ROS Python package metadata, sau đó thiếu gymnasium vì dùng system Python mà chưa thêm venv hiện có. Đã sửa đường dẫn runtime để tái sử dụng venv, không cài package. Các setup errors không được tính thành runtime outcomes.

Core `repo/core` hiện là ros_gz_bridge ngày 7/12; không dùng nó để giải thích Nav2 -11 ngày 9/12.

## Bằng chứng và lệnh

Tất cả raw artifacts mới ở `ai/evidence/nav2_stale_stamp_diagnosis_20261209/`:
- `zero_smoother_fixture.py`, `events.jsonl`, `summary.json`, `smoother_process.log`.
- `stock_lifecycle.log`, `stock_lifecycle.cleanup.json`, `baseline_lifecycle_prefix_current.txt`.
- `patched_lifecycle_domain230.log`, `patched_lifecycle_domain230.cleanup.json`, `patched_lifecycle_prefix.txt`.
- `patched_lifecycle.log` (domain 233 setup FAIL).
- `upstream/` source tham khảo.

Smoother fixture: source `/opt/ros/jazzy/setup.bash`, chạy `timeout 35s /usr/bin/python3 ai/evidence/nav2_stale_stamp_diagnosis_20261209/zero_smoother_fixture.py`; exit 0.

Lifecycle fixture dùng `timeout 30s /usr/bin/python3 ai/evidence/stage_c_orderly_shutdown_20261207_01/run_lifecycle_repro.py OUTPUT true`, source Jazzy + bridge + Robot Aplus overlay. Bổ sung lifecycle overlay cho nhánh patched. PYTHONPATH gồm repo ai/scripts, ai/src, venv site-packages, ROS site-packages và /usr/lib/python3/dist-packages.

## Quyết định tiếp theo

- **PASS:** zero-only installed smoother header-preservation fixture; isolated lifecycle overlay teardown.
- **FAIL:** stock lifecycle fixture teardown -11; domain 233 fixture startup.
- **BLOCKED:** full Nav2 stale-command mechanism và latest full-stack teardown chưa được xác minh.
- **NOT RUN:** full Gazebo requalification, new held-out entry, training/tuning hoặc motion.

Cần ghim và xác minh dependency overlay trước launch (resolved package/library path + hash, không chỉ source filename). Cần thêm zero-only fixture chuỗi smoother → collision monitor → adapter với input/output receipt traces để phân biệt stale output do timer, do transport hoặc do upstream ngừng cập nhật. Không thay freshness 300 ms, watchdog 300 ms hoặc stop 0.85 s.

C4 tiếp tục NO-GO. Có một cấu hình lifecycle được kiểm chứng để phục hồi môi trường; chưa có cơ sở để resume benchmark.


## Addendum — chuỗi zero-only, dependency guard và full stack

### Bằng chứng chuỗi component

Chạy `zero_chain_fixture_v2.py` với executable smoother/collision monitor đã cài, scan tổng hợp 5 m và vùng stop tĩnh. Các topic chẩn đoán riêng; không có actuator. Guard adapter dùng chính hàm production `nav2_command_rejection_reason`.

- `chain_direct_v2/summary.json`: **PASS**, 6 accepted, 0 stale rejected, max source age **287.544704 ms**.
- `chain_injected_100ms/summary.json`: **PASS fault injection**, 4 accepted, 2 stale rejected, max source age **389.218826 ms**, delay được chèn chủ động 100 ms. Đây là lỗi được tạo để kiểm tra contract, không phải bằng chứng delay thực sự trong run cũ.
- Cả hai node thoát mã 0 trong hai fixture. Chỉ zero đã được phát. Không có exact per-message matching claim.
- Fixture đầu `chain_direct/` FAIL startup vì YAML mảng rỗng không mang kiểu ROS parameter. Log được giữ. Bản v2 dùng cấu hình scan và circle hợp lệ. Một lỗi syntax khi tạo v2 đã được sửa trước khi thực thi v2; không tính thành ROS runtime outcome.

Kết luận: giữ source stamp qua pipeline là hành vi thực tế; adapter từ chối output quá 300 ms như contract yêu cầu. Chưa có bằng chứng để nới freshness hoặc tự thay stamp của lệnh cũ.

### Sửa thiếu sót runtime dependency

Thêm `ai/src/robot_aplus_rl/nav2_runtime_dependencies.py`, requirements YAML và guard trong benchmark runner trước khi tạo ledger/khởi chạy process. Probe con chỉ load thư viện bằng SONAME và đọc /proc/self/maps, đối chiếu package prefix cùng SHA-256 đã kiểm định. Probe không tạo ROS node và không có actuator.

Bản sửa giữ nguyên threshold và command semantics; không cài hay patch gói hệ thống. Trace `attempt_started` sau này sẽ lưu resolved dependency identity. Dry-run chỉ preview nên không được coi là runtime readiness proof.

- `runtime_stock_rejection.json`: **REJECTED**, đúng stock SHA-256.
- `runtime_overlay_acceptance.json`: **PASS**, đúng patched SHA-256 và actual loader mapping.
- Test kiểm tra hash sai, prefix khác mapping, probe lỗi và runner từ chối trước tạo ledger/process.
- Guard hiện nằm ở benchmark runner; caller trực tiếp của verifier phải gọi cùng guard trước launch như script kiểm định mới. Không tuyên bố standalone verifier đã tự kiểm tra dependency.

Source/config đã thay đổi: plan v9 không còn phù hợp với current source; không resume/retry plan đó. Cần source freeze và review provenance mới trước benchmark.

### Gazebo full-stack zero-only

`run_full_zero.sh` source bridge + Robot Aplus build mới + lifecycle overlay, gọi dependency guard, rồi chạy verifier 15 s zero-only trên **open-validation-00-00**. Không navigation episode, không policy worker hoặc navigation goal.

`nav2_full_zero/result.json`: **PASS**:
- Explicit supervisor và watchdog arm accepted, epoch 0; fresh post-arm inputs.
- 429 final command samples, **0 nonzero**; wheel targets giữ zero.
- **0 watchdog expirations**, max observed watchdog status source age **76.864 ms**.
- Ground-truth position/yaw drift **0**.
- Một ROS final publisher (command_safety_supervisor), một command bridge subscriber; identity snapshots nằm trong result.
- Không navigation goal, không Nav2 candidate được tạo (`nav2_command_input_count=0`).
- Explicit stop event `stagec-zero-prearm-1908`.
- Container PID 2156 **exit 0**; simulation/supervisor/Nav2 cleanup không còn live member.
- `stop_metrics=null`: zero-only test không kiểm định moving-stop latency.

Kết quả này xác minh full-stack startup/arm/zero/teardown sau phục hồi environment; không xác minh lỗi stale command khi điều hướng hoặc mở motion gate.

### Regression source mới

- Full pytest sau source Robot Aplus overlay đúng: **760 passed, 3 warnings**, exit 0, 45.30 s. `retry_01_pytest.log`, `retry_01_pytest.xml`, `retry_01_pytest.exit`.
- Lần đầu **755 passed, 5 failed** vì thiếu Robot Aplus overlay khiến Xacro không tìm thấy package description. Giữ `pytest.log` / `pytest.xml` / `pytest.exit=1`; không sửa test hoặc production code để bỏ qua.
- Hai ROS packages build **PASS**, summary 2 packages finished; `colcon_build.log`. File shell `colcon_build.exit` rỗng do cách truyền biến qua launcher, không dùng nó làm bằng chứng exit code. Tool completion và summary build đã được kiểm tra; sự thiếu sót status file được giữ.
- compileall và tracked diff-check **PASS**, exit 0 trong `retry_01_compileall.exit` và `retry_01_diff_check.exit`.
- `core` lịch sử vẫn là ros_gz_bridge dump ngày 7/12, 151900160 bytes; không dùng làm Nav2 crash evidence.

**Gate C2 motion vẫn BLOCKED bởi vấn đề command freshness chưa định vị đầy đủ.** Không đổi failed episodes thành PASS, không chạy thêm benchmark/motion. C4 NO-GO tiếp tục; đã có một correction môi trường được kiểm chứng và source guard ngăn tái sử dụng nhầm lifecycle package.

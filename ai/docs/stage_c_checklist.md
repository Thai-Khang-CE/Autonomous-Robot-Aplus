> **Trạng thái cập nhật 2026-12-08:** B1b bounded safety đã có bằng chứng PASS; PPO/SAC pilot 5/15/45 giây ở 0,07 m/s, ±0,15 rad/s đều chuyển động hướng goal và dừng an toàn, chưa tới goal. Episode SAC dài hơn FAIL `scan_stale` khi armed; dừng mở rộng motion. Đã tái hiện và sửa riêng race timestamp trong observer, zero-only 120 s sau sửa PASS. Đang kiểm chứng no-motion cấu hình vật lý 2 ms để cải thiện headroom sensor. Stage C chưa hoàn thành, held-out benchmark chưa chạy. Các trạng thái ngày 2026-12-07 bên dưới là lịch sử. Xem [pilot hiện hành](navigation_policy_pilot_results.md), [race observer](observer_freshness_race_analysis.md) và [snapshot v4](stage_c_runtime_freeze.md).

# Checklist Stage C — Benchmark điều hướng trong Gazebo

## Quyết định hiện hành — 2026-12-07

Người dùng đã yêu cầu chốt thông số và tiếp tục Stage C-SIM trong Gazebo sau từng safety gate. Protocol làm việc hiện tham chiếu manifest v3: 300 held-out scenario (100 mỗi nhóm, 10 unique world/category), 90 validation scenario (30 mỗi nhóm), goal tolerance 0.25 m, hold 1.0 s, timeout 120 s mô phỏng. Acceptance spec chính thức vẫn chưa xác minh; Stage C hiện chưa hoàn thành.

Phạm vi hiện hành là **Stage C-SIM** sau B1b. Người dùng đã cho phép hoàn tất Stage C trong Gazebo sau từng safety gate và đã chốt các con số trong protocol làm việc. Acceptance specification chính thức, task ID và người duyệt bên ngoài repo vẫn chưa xác minh; checklist này không biến các giá trị làm việc thành yêu cầu chính thức. Không điều khiển robot thật.

## Chuẩn bị offline

- [ ] **Chốt đặc tả và người duyệt.** Ghi nguồn, phiên bản, người chịu trách nhiệm, tiêu chí nghiệm thu, thời lượng và phạm vi chuyển động được duyệt. Đối chiếu [hồ sơ B1b](b1b_completion_review.md) với các điều kiện vào Stage C. Nếu có yêu cầu hoàn tất điều hướng để vào Stage C, duyệt riêng pilot đó.
- [ ] **Đóng băng cấu hình và checkpoint.** Ghi Git SHA hoặc SHA bản diff, ROS/Gazebo/RMW, profile UDP loopback, world, model, footprint, cấu hình LiDAR, observation 11D, action scaling, giới hạn và SHA-256 checkpoint PPO/SAC. Ghi rõ cách tái lập trên đúng môi trường.
- [ ] **Định nghĩa một episode.** Chốt vị trí và hướng xuất phát, mục tiêu, bán kính đích, thời gian giữ trong vùng đích, timeout, tiêu chí collision bằng contact hoặc ground truth và thứ tự ưu tiên khi nhiều điều kiện cùng xảy ra. Ghi rõ thời gian mô phỏng cho episode và monotonic wall cho safety/runtime. Chốt reset, đồng bộ clock/TF, sensor tươi, arm tường minh và tình huống hạ quyền.
- [x] **Đóng băng bộ kịch bản offline v3.** Dùng manifest có ID và phiên bản world/map, pose đầu/đích, seed và đường tham chiếu nếu có. Chia open, indoor và narrow. Tách train, validation và test; giữ kín tập test đối với tuning. Kiểm tra lối đi đủ rộng cho footprint và đích khả thi. Manifest v3 hiện hành: 90 validation (30/category) và 300 held-out test (100/category), 10 unique worlds/category; test IDs đã freeze trước tuning và giống nhau cho Nav2/PPO/SAC. Route/hash/SDF/package-share path validation PASS; acceptance spec chính thức chưa xác minh.
- [ ] **Chuẩn bị Nav2 baseline.** Xác minh phiên bản planner/controller, map, localization, footprint và luồng lệnh; giữ một phương pháp điều hướng hoạt động mỗi lần. Nav2, PPO và SAC phải đi qua cùng supervisor và giới hạn được chốt. Ghi chênh lệch thông tin giữa Nav2 có map/localization và DRL dùng LiDAR cùng mục tiêu tương đối.
- [x] **Định nghĩa metric và kiểm thử offline.** SR, CR, TR trên episode hợp lệ; thời gian tới đích trên episode thành công; path length từ pose đã chọn; SPL chỉ khi có shortest feasible path tính theo footprint. Báo riêng kết quả theo nhóm, mẫu số hợp lệ và tất cả lượt đã thử, hỏng hạ tầng, safety interventions, clearance và timing. Với so sánh tỷ lệ, ghi khoảng tin cậy và số mẫu. Mục tiêu SR ≥80% là mục tiêu roadmap cần kiểm chứng.
- [ ] **Chuẩn bị bộ lưu bằng chứng.** Mỗi episode lưu manifest, hash, seed, log candidate và lệnh áp dụng, pose/odom, sensor age, stop trigger, outcome và lý do. Tách seed huấn luyện, seed kịch bản và lần lặp đánh giá. Kiểm thử các trường hợp thành công, va chạm, timeout, lỗi hạ tầng và trace thiếu bằng dữ liệu tổng hợp.
- [ ] **Định nghĩa cổng dừng và cơ chế abort của pilot.** Xác minh quyền publisher, watchdog, nguồn clock, sensor/TF và abort trực tiếp xuống Gazebo. Đo thời điểm abort yêu cầu và thực sự latch, bao gồm độ trễ khởi chạy client. Chốt cách dừng cả batch khi xảy ra lỗi an toàn hoặc mất bằng chứng.

- [ ] **Xác nhận lại cấu hình pilot sau B1b.** Fixture B1b dùng LiDAR 20 Hz theo thời gian mô phỏng và bridge lệnh Fast DDS UDP loopback riêng. Chốt tần số LiDAR, tải/RTF, fingerprint và ngưỡng dừng của cấu hình Stage C. Kiểm tra reset/re-arm theo episode và đo latency của abort theo mốc latch dưới tải dự kiến trước pilot.

## Chỉ thực hiện sau phê duyệt chuyển động tương ứng

- [ ] **Pilot điều hướng và dừng.** Chạy riêng Nav2, PPO và SAC trên một số kịch bản kiểm soát đã chốt. Xác nhận cả chuyển động, tới đích theo tiêu chí và dừng đúng. Đối chiếu lệnh áp dụng, ground truth, odometry, contact và trace. Dừng ở lỗi bắt buộc đầu tiên. Pilot không tính vào kết quả held-out nếu dùng để chỉnh cấu hình.
- [ ] **Chạy thử pipeline đánh giá trên lô nhỏ.** Kiểm tra reset độc lập, dữ liệu đúng episode, mẫu số hợp lệ, ổn định simulator và log đủ cho cả ba phương pháp.
- [ ] **Chạy benchmark held-out đã đóng băng.** Dùng cùng kịch bản, giới hạn, điều kiện kết thúc và số lần lặp đã quyết định. Lưu mọi lượt thử và mọi failure, phân biệt lỗi hạ tầng với va chạm hoặc timeout policy.
- [ ] **Phân tích và tối ưu theo vòng có kiểm soát.** So sánh theo nhóm, ghi giới hạn của baseline và thông tin đầu vào. Chỉ tuning trên validation, lưu checkpoint mới riêng và giữ checkpoint gốc. Cấu hình thay đổi phải có lần đánh giá phù hợp với contract.
- [ ] **Chốt báo cáo và khả năng tái lập.** Xuất bảng mỗi episode, số liệu tổng hợp, danh sách failure, script/lệnh chạy và manifest. Đánh giá mục tiêu roadmap từ số liệu thực, ghi known limitations và điều kiện đánh giá release. Stage C-REAL và phần cứng thuộc phạm vi riêng.

[Kiểm kê nguồn và trạng thái Stage C](stage_c_scope_inventory.md)

Trạng thái hiện tại: các B1b fixture PASS lịch sử vẫn được giữ, nhưng cổng Stage C motion ở cấu hình Gazebo hiện dùng đang **BLOCKED** bởi stale scan/simulator stall. C0 offline prep **PARTIAL PASS**; C1 pilot và benchmark **NOT RUN**. Xem [Stage C execution status](stage_c_execution_status.md) và [hồ sơ B1b có addendum mới](b1b_completion_review.md).



## Công cụ chuẩn bị offline

- [x] Protocol làm việc và metric definitions được lưu; official capstone acceptance values/approver vẫn chưa xác minh.
- [x] Bộ tổng hợp episode thuần Python xử lý outcome counts, Wilson intervals, path/SPL và safety events.
- [x] Paired cluster bootstrap so sánh success theo cùng scenario IDs, phân tầng category và resample theo world SHA; test mismatch/infrastructure/low-cluster cases.
- [x] Manifest v3 đã freeze: 300 held-out + 90 validation; 30 test maps duy nhất, 10/category. Hashes, route feasibility và 39 SDF PASS.
- [x] Regression ngày 2026-12-07: 326 pytest PASS, hai ROS packages build PASS, compileall PASS, git diff --check PASS. Logs tại ai/evidence/stage_c_finalization_20261207_01/.
- [ ] Checkpoint hashes/config fingerprint và episode evidence pipeline end-to-end còn thiếu.
- [ ] Gazebo simulator/sensor freshness gate cần sửa và xác minh trước bất kỳ chuyển động Stage C nào.
## Addendum runtime gate — 2026-12-07

- [x] Strict zero-only pre-arm trên default WSL renderer, manifest v3, build unique_v3.
- [x] Zero-only independent abort-guard: Gazebo watchdog ghi emergency_stop và lệnh cuối vẫn zero.
- [ ] Bounded moving-stop: **FAIL** — không đủ odometry motion trước stop để đo stopping; không được tính là stop PASS.
- [ ] B1b/C1 Stage C motion, policy navigation và held-out benchmark: vẫn BLOCKED/NOT RUN.
- [ ] Chưa xác minh checkpoint PPO/SAC trong workspace cho Stage C.

Xem [runtime gate update](stage_c_runtime_gate_update.md) và giữ nguyên các raw run PASS/FAIL.

## Current gate update — bounded stop evidence, 2026-12-07

- [x] Failure artifact writer isolated: exception odometry, final commands, and watchdog status are preserved independently and existing files are not truncated; three focused tests PASS.
- [x] Current regression after this correction: 329 pytest PASS, both ROS packages build, compileall and git diff --check PASS.
- [ ] Motion-stop acceptance remains open: latest bounded pulse had three nonzero wheel-target samples but did not meet the pre-stop odometry velocity gate. Do not start PPO/SAC/Nav2 or held-out episodes.
- [ ] Stage C remains incomplete: checkpoint identity and goal-navigation evidence are not verified; C2/C3/C4 remain NOT RUN.
- [ ] Historical watchdog timing root cause remains unresolved.

## Cập nhật tái xác minh ngày 2026-12-07

Đã tìm và xác minh lại checkpoint PPO/SAC seed 0, gồm replay CPU. Pre-arm zero-only và abort độc lập PASS. Lần moving-stop tiếp theo có odometry 0,01422 m/s trước trigger và xác minh offline thời điểm bắt đầu dừng trong 0,081 s, nhưng **FAIL** vì supervisor phát một lệnh khác zero khoảng 7,947 ms sau trigger, trước lúc xử lý callback stop. Kết quả mới thay thế mô tả blocker hiện hành phía trên. Gate B1b/C1 vẫn **BLOCKED** và C2–C4 tiếp tục **NOT RUN**. [Kết quả và trace](stage_c_stop_trigger_ordering.md).

## Cập nhật xác minh stop và pilot

Ba phép dừng theo deadline PASS trên cùng world validation, gồm đi thẳng và hai hướng quay kết hợp. Gate zero-only của cấu hình pilot Nav2 đích gần FAIL vì LiDAR/TF quá tuổi và heartbeat abort bị gián đoạn. Không phát goal hoặc lệnh chuyển động trong hai lần kiểm tra pilot. Pilot, PPO/SAC closed-loop Stage C và benchmark vẫn NOT RUN. [Kết quả mới và giới hạn](stage_c_scheduled_stop_verification.md).

## Cập nhật runtime Nav2

Kiểm tra AMCL/Nav2 và metadata topic Gazebo đã chuyển sang API trực tiếp. Cấu hình llvmpipe 2 luồng xác nhận unique command và arm bằng zero, rồi FAIL vì gap LiDAR native 500 ms. Giữ cổng pilot BLOCKED, chưa gửi goal. [Báo cáo kiểm tra và các nguyên nhân phân biệt](stage_c_nav2_runtime_stability.md).

## Cập nhật pilot Nav2 đạt đích

Nav2 đã hoàn thành một pilot Gazebo đích 0,60 m và đạt ground-truth 0,2436 m với dwell 1,012 s. Cấu hình thử: Nav2 composed, bản sao world 2 ms, LiDAR 30 Hz, native abort và giới hạn 0,02 m/s / ±0,04 rad/s. Cleanup container còn SIGSEGV, kể cả khi chỉ gửi tín hiệu tới launch owner. Chính thức hóa benchmark, PPO/SAC piloting và benchmark held-out chưa chạy. [Chi tiết run và giới hạn](stage_c_nav2_composed_pilot.md).

## Cập nhật teardown và pilot PPO/SAC — 2026-12-07

Teardown Nav2 trên cấu hình pilot đã PASS zero-only hai lần sau khi dùng bản vá Jazzy lifecycle manager và giữ thư viện behavior trong vòng đời container. Lần source chính thức xác nhận mã thoát container 0 và 427 lệnh cuối đều zero. Trong hồ sơ cũ, PPO và SAC đã chuyển động rồi dừng khi hết 120 s mô phỏng, cả hai chưa đạt đích. PPO dừng ở vùng goal theo odometry dù ground truth còn cách 0,521 m. SAC bị supervisor từ chối scan `+Inf` do cấu hình no-return khác worker, đã đồng bộ và xác minh replay. Lượt này chỉ chạy zero-only. Gate benchmark vẫn BLOCKED vì còn xác minh pilot chính xác theo ground truth và độ ổn định heartbeat nhiều phiên. [Báo cáo và raw evidence](stage_c_nav2_cleanup_and_policy_feedback.md).
<!-- STAGE_C_C4_ASSESSMENT_2026_12_09 -->


## Addendum — trạng thái hiện tại 2026-12-09

- [x] **C0 offline preparation:** protocol, manifest và metric tooling tồn tại; acceptance specification chính thức vẫn chưa xác minh.
- [~] **C1 navigation qualification:** có một success episode PPO và một SAC trên cùng open scenario; chưa đủ để xác nhận full qualification.
- [ ] **C2 held-out benchmark:** 2/900 policy entries được nhận; Nav2 attempt safety-aborted; 897 entries chưa chạy. Dừng sau failure, không retry.
- [~] **C3 analysis & optimization:** hoàn tất phân tích mô tả n=1/method; optimization, robustness và inferential comparison chưa chạy.
- [x] **C4 release assessment:** lập assessment với quyết định **NO-GO**. Đây là deliverable đánh giá, không phải Stage C release acceptance.

Bằng chứng mới nhất: [C3 partial analysis](stage_c_c3_partial_analysis_2026-12-09.md), [C4 release assessment](stage_c_c4_release_assessment_2026-12-09.md), [Nav2 raw run](../evidence/stage_c_c2_benchmark_20261209_09/plan/attempts/001-nav2-open-held_out_test-00-00/).

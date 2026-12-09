# Stage C4 — Simulation Release Assessment (2026-12-09)

## Quyết định phát hành

**NO-GO — chưa đủ bằng chứng để tuyên bố Stage C hoàn tất hoặc phát hành simulation release.**

Đã hoàn tất tài liệu đánh giá release dựa trên hiện trạng và evidence có thể kiểm tra. Quyết định NO-GO không phải là kết quả nghiệm thu chính thức: acceptance specification của capstone vẫn `unverified`. Plan v9 dùng `user_authorized_working_protocol`; đây là protocol làm việc, không thay thế phê duyệt thể chế/chủ dự án.

## Ma trận tiêu chí

| Hạng mục | Trạng thái | Căn cứ |
|---|---|---|
| B1b safety / policy motion | **LIMITED EVIDENCE; REVIEW PENDING** | Có các bounded motion và fault-containment results lịch sử. Episode Nav2 mới nhất bị supervisor chặn vì command timestamp stale; stop latency của lần abort này không được xác minh trong ngưỡng 0.85 s. Không nâng các kết quả giới hạn thành full acceptance. |
| C0 protocol / manifest | **PARTIAL PASS** | Có protocol, manifest, metric code và plan bất biến; official acceptance specification chưa xác minh. Freeze receipt ghi previous model physical equivalence là UNVERIFIED. |
| C1 closed-loop qualification | **PARTIAL / NOT ACCEPTED** | PPO và SAC mỗi policy có một goal-reaching episode đã được revalidate trên một open scenario. Nav2 chưa hoàn tất goal; localization/feedback và fault-handling qualification đầy đủ chưa được chứng minh qua nhiều scenario. |
| C2 held-out benchmark | **FAIL / INCOMPLETE** | 2/900 policy entries được nhận; Nav2 entry bị safety-abort sau một lệnh zero cũ 316 ms. Còn 897 entry NOT RUN; không có đủ dữ liệu cho SR/CR/TR/SPL comparison. |
| C3 analysis / optimization | **PARTIAL** | Có phân tích mô tả n=1/PPO và n=1/SAC trên cùng scenario. Không có inferential comparison, validation sweep, robustness analysis, tuning hay retraining. |
| C4 release readiness | **NO-GO** | Không đạt coverage benchmark, chưa xác minh mọi safety/reproducibility criteria và chưa có formal acceptance spec. |

## Lý do giữ NO-GO

1. Nav2 run đã tạo một active safety event. Adapter từ chối lệnh `TwistStamped` zero có source stamp 100.588 s khi sim time 100.904 s; supervisor emergency-stop được kích hoạt. Safety system fail-closed, nhưng nguyên nhân upstream khiến stamp bị giữ cũ và khả năng phục hồi chưa được xác minh.
2. `exception_stop_observation.json` ghi stop latency chưa verified. Watchdog zero target sau stop không đủ để chứng minh tiêu chí 0.85 s.
3. PPO/SAC có mỗi method đúng một success trên một open scenario. Kết quả không đại diện các category indoor/narrow hoặc policy population.
4. 897/900 schedule entries chưa chạy. Không thể đánh giá mục tiêu 80% hoặc so sánh Nav2/PPO/SAC.
5. Nav2 container cleanup có return code -11, chưa có root cause.
6. Acceptance specification chính thức chưa tìm thấy/xác minh. Working protocol không thể tự làm bằng chứng formal approval.

## Bằng chứng giữ nguyên

- Benchmark plan v9: SHA-256 `84a24f58deba38aad4b1605249fb3b58ddcaaf85920345b5b781aeed8227d483`.
- Frozen schedule SHA-256 `87a43099129b6bb1af77d952c39088b3a5d6ea954c159ddf46c110977ea1e155`.
- PPO/SAC adoption receipts và raw traces nằm ở các thư mục plan 04 và plan 07.
- Nav2 thất bại và cleanup evidence nằm tại `ai/evidence/stage_c_c2_benchmark_20261209_09/plan/attempts/001-nav2-open-held_out_test-00-00/`.
- Regression artifacts hiện tại: `ai/evidence/stage_c_c2_benchmark_20261209_09/regression/`.

## Điều kiện để xem xét lại

Đây là danh sách công việc còn lại, không phải quyền tự chạy thêm chuyển động:

1. Phân tích offline vì sao source timestamp Nav2 giữ ở 100.588 s và vì sao một zero command stale bị phát tới adapter; không nới freshness/watchdog limit và không chấp nhận lệnh cũ.
2. Chẩn đoán riêng Nav2 container return code -11 từ logs/core evidence nếu còn; không gán nguyên nhân nếu không có trace.
3. Xây unit/integration fixture xác nhận freshness, zero-stop và failure semantics; chạy regression sau mọi sửa đổi.
4. Trình kết quả cho review và lập plan/source freeze mới có provenance rõ ràng. Các entry đã quan sát không được ghi đè hoặc chạy lại như thể chưa từng thấy.
5. Chỉ mở lại Gazebo motion khi safety gate liên quan được review/pass; sau đó tiếp tục các scenario chưa chạy theo protocol được phê chuẩn.
6. Hoàn tất benchmark, C3 analysis đủ dữ liệu và kiểm tra formal acceptance trước khi xem xét release.

Không có chuyển động mới, huấn luyện, tuning, push, merge, thay đổi main hoặc Overleaf trong lần đánh giá này.

## Kiểm tra môi trường

- Full pytest trên working tree hiện tại: **751 PASS**, exit code 0; 751 progress dots, không có failure/error marker. Log: `regression/pytest_full_retry_02.log`.
- Colcon: **2 packages PASS** (`robot_aplus_description`, `robot_aplus_simulation`); log: `regression/colcon_build_current.log`.
- Python compileall: **PASS**, log `regression/compileall.log`.
- `git diff --check`: **PASS**, log `regression/git_diff_check.log`.
- Runtime environment: Ubuntu 24.04 / WSL2, ROS 2 Jazzy, Gazebo Harmonic 8.15.0, Python 3.12.3. Không chạy lại Gazebo sau safety abort.

Kết luận cuối: **báo cáo C4 đã được lập; Stage C-SIM và release acceptance CHƯA HOÀN TẤT.**


## Git state tại thời điểm hoàn tất báo cáo

- Branch: `feat/gazebo-policy-adapter`
- HEAD: `8d421dd0944b6ee0d47b216ff4b2f2617ccaa158`
- Working tree: **dirty** — 20 tracked files modified, 304 untracked status entries; không có tracked deletion/rename.
- Không tạo commit, push, merge hay sửa main.
- Snapshot đầy đủ: `ai/evidence/stage_c_c2_benchmark_20261209_09/regression/git_status_after_c4_reports.txt`.


## Addendum — chẩn đoán offline tiếp theo, 2026-12-09

Đã kiểm tra installed velocity smoother chỉ với zero trên topic chẩn đoán: 6 output giữ source stamp, tuổi tối đa 278.8 ms, process exit 0. Cấu hình giữ stamp đầu vào giải thích cơ chế stamp lặp; chưa đủ timestamps để phân rã tuổi 316 ms của full Nav2 attempt.

Môi trường benchmark đã bỏ sót lifecycle overlay từng được kiểm định. A/B fixture không actuator tái hiện stock lifecycle container -11, còn patched overlay thoát sạch. Đây là bằng chứng môi trường và minimal-fixture, chưa xác minh library mapping của full Nav2 PID đã kết thúc hoặc khẳng định đã sửa toàn bộ full-stack -11.

Chi tiết và raw evidence: [chẩn đoán Nav2](nav2_stale_stamp_and_overlay_diagnosis_2026-12-09.md). Không có Gazebo motion mới. C4 giữ NO-GO; goal toàn bộ Stage C còn active.


## Addendum — full-stack zero-only sau dependency guard, 2026-12-09

Lifecycle dependency guard đã được thêm vào benchmark runner: stock library bị từ chối; actual loader mapping/hash của overlay phải khớp qualification receipt. Phiên Gazebo zero-only với đúng overlay **PASS**: 429 final commands zero, 0 watchdog expiry, ground-truth drift 0, explicit arm/stop accepted, Nav2 container exit 0 và cleanup không còn process sống. Không goal/policy/motion; không moving-stop measurement.

Current regression: **760 pytest PASS**, 2 ROS packages build PASS, compileall/diff-check PASS. Failure đầu do thiếu workspace overlay được giữ cùng raw logs. Plan v9 không resume vì current source/config thay đổi. Lỗi Nav2 source-command age 316 ms khi điều hướng chưa định vị đầy đủ; C2 motion vẫn BLOCKED và C4 giữ NO-GO. Xem [chẩn đoán cập nhật](nav2_stale_stamp_and_overlay_diagnosis_2026-12-09.md), raw evidence `ai/evidence/nav2_stale_stamp_diagnosis_20261209/`.


## Addendum — delivery margin và integer-time fix, 2026-12-09

Đã kiểm định candidate Nav2 chỉ giảm upstream velocity_timeout từ 0.3 xuống 0.2 simulation seconds. Consumer source-age limit 0.3 sim s, watchdog 0.3 wall s và stop limit 0.85 wall s giữ nguyên. A/B zero-only với delay chèn xác nhận margin tốt hơn nhưng không chứng minh root cause của historical command-age 316 ms.

Candidate qua zero-only, arc moving-stop và Nav2 validation pilot 5/15/60 wall seconds; các pilot có chuyển động thật, 0 command rejection, container exit 0, stop trong 0.85 s. Chưa tới goal. Không tính vào held-out metrics.

Validation episode đầy đủ sau đó FAIL verifier dù native watchdog chạy đúng 120000000000 ns. Root cause mới đã xác định: float 7.948 + 120.0 lớn hơn 127.948 một lượng rất nhỏ. Đã sửa sang integer-nanosecond comparison; tests kiểm tra deadline -1/0/+1 ns. Offline replay xác nhận timeout và đo stop 0.020883/0.020977 s (Gazebo/odom); raw run vẫn giữ FAIL.

Regression sau fix: **766 pytest PASS**, compileall/diff-check PASS, exit 0. Hai ROS packages build PASS trước Python-only boundary fix, source C++/launch không đổi. Runtime sau fix boundary NOT RUN ở vòng này; giữ gate review/requalification trước held-out. **C4 vẫn NO-GO và goal Stage C còn active.**

[Báo cáo đầy đủ và raw paths](nav2_delivery_margin_verification_2026-12-09.md). Không có commit/push/merge/main/Overleaf changes.

# Xác minh tích hợp owner gate

## Kết quả

PASS cho owner gate và đúng một strict zero-only preflight. Đủ điều kiện đưa ra review để thực hiện qualification 10 lượt riêng. Chưa phê duyệt chuyển động hoặc chứng minh độ tin cậy 10/10. Nguyên nhân historical 304,510 ms và publish 318,592 ms vẫn UNRESOLVED.

## Khởi tạo không đặc quyền

Fixture dùng supervisor thật chạy user nvviet05. Biến AP_OWNER_MARKER trỏ tới một đường dẫn tracefs không truy cập được, supervisor vẫn khởi tạo và tạo /cmd_vel publisher. Constructor hiện không tham chiếu AP_OWNER_MARKER. PID/TID collector đặc quyền không chạy trong chu kỳ này. Optional native identity record được ghi ở thư mục evidence do user sở hữu, mọi lỗi ghi file hoặc lấy GID vẫn fail-closed trong chế độ verification.

Fixture xác minh GID native khớp endpoint đầy đủ, tạo publisher thứ hai thật và kiểm tra gate reject, kiểm tra unknown metadata reject, process start_ticks cũ reject và child đã kết thúc reject. Unknown/stale negative tests không được phát lệnh nonzero. Fixture result.json ghi từng kết quả. Cơ chế fake unknown/stale dùng input validation có chủ đích; publisher duplicate và supervisor startup dùng ROS thật.

## Một lượt strict tích hợp

ROS domain 104, discovery LOCALHOST, partition robot_aplus_qualification_latency_strict. Source ROS Jazzy, workspace hiện tại và overlay bridge diagnostic đã có. Lệnh trong ai/evidence/owner_gate_integration/run.sh; chạy strict 104 đúng một lần, exit 0.

Supervisor PID 843, /proc start_ticks 1141990, boot ea28c212-0d30-44cc-b9fd-3ed571f00fdf. Native GID 010ffb464b033a3e0000000000001a03 khớp duy nhất /cmd_vel endpoint, node command_safety_supervisor, namespace /, type geometry_msgs/msg/Twist. PID/start/boot được kiểm tra liên tục và metadata known ổn định 598,707 ms tại gate, cao hơn yêu cầu 100 ms. Recheck diễn ra ngay trước arm.

Clock source đơn được kiểm bởi preflight; epoch 0. Source watchdog status wall 11428,269783 s, arm trace wall 11428,277165648 s, tuổi status khoảng 7,383 ms. Supervisor arm yêu cầu feedback clock/sensor/TF và downstream zero_only còn fresh. Explicit arm requested wall 11428,273316193 s, response accepted ở 11428,281581120 s. Chỉ có một arm transition. Probe không phát candidate velocity. Downstream qualification motion authorization không được kích hoạt trong phép thử zero-only.

Supervisor ghi 461 publish call và return không thiếu; bridge có 414 callback với sáu event đầy đủ cùng ROS shutdown event. Watchdog nhận 106 command và refresh 106 lần, sequence liên tục, dropped=0. Khác biệt count ngoài cửa sổ lease được giữ nguyên theo semantics tracing đã ghi ở báo cáo trước; không dùng payload zero để ghép từng message.

Tuổi lease tối đa 145,170 ms, không có expiration. 33 command CSV quan sát được đều zero. Mọi supervisor publish payload zero, watchdog không có wheel_targets_zero=false. stop event có timestamp được kiểm tra nằm giữa trigger/ack. ROS /cmd_vel owner duy nhất, Gazebo input và guarded publisher mỗi nhánh duy nhất trước/sau stop. Raw endpoint, native identity, bridge, clock, supervisor, watchdog và stop logs được giữ trong strict/.

## Regression hiện tại

157 pytest PASS, một matplotlib warning. Hai ROS package build PASS. py_compile và git diff --check PASS, mã thoát 0. Lệnh chính xác trong regression.sh, fixture.py, run.sh. Runtime Python 3.12.3, Gazebo 8.15.0, ROS Jazzy, package ros-jazzy-ros-gz-bridge 1.0.25-1noble.20261105.093704, RMW Fast RTPS. Overlay bridge cùng nguồn diagnostic trước đó. Chưa định lượng overhead toàn pipeline; dùng instrumentation hiện hữu, không chạy scheduler collector.

Không sửa source production trong lượt này. Thêm fixture, runner, validator và báo cáo ở evidence mới. Các sửa owner gate trước đó được giữ và đã chạy qua tích hợp. Failure PermissionError lịch sử được bảo toàn trong owner_identity/strict, khác với run hiện tại PASS.

## Gate và Git

Owner gate integration PASS, sẵn sàng review qualification 10-run zero-only riêng. Gate motion vẫn đóng. Qualification 10 lượt và SAC/PPO movement NOT RUN. Watchdog timeout 300 ms và stop threshold 0,85 s giữ nguyên. Zero-only không đánh giá actual moving-stop latency.

Branch feat/gazebo-policy-adapter, HEAD 8d421dd0944b6ee0d47b216ff4b2f2617ccaa158. Working tree có các thay đổi/untracked trước đó và evidence mới. Không commit/push/merge. Exact status và diff summary ở ai/evidence/owner_gate_integration/git-status.txt và git-diff-stat.txt. Full tracked diff đã review được lưu reviewed.patch.


## Cập nhật qualification và lifecycle

Attempt zero-only mới ở ai/evidence/prearm_qualification_finalized dừng tại run_02: run_01 PASS đầy đủ, run_02 FAIL lifecycle/evidence, run_03–10 NOT RUN. Lease max run_01 114,420 ms, run_02 140,857 ms, không ghi expiration; không nonzero. Run_02 launch return 2, Gazebo orphan và thiếu watchdog summary khiến Gate 1 BLOCKED. Không coi đây là watchdog failure trong armed window. Historical expiration 304,510 ms và publish latency 318,592 ms vẫn UNRESOLVED. Xem evidence_finalization_verification.md. Sau failure, helper cleanup được sửa offline để chờ cả active process group; 161 pytest và hai ROS builds PASS, py_compile/diff check PASS. Không chạy lại integration sau sửa, không commit hoặc motion.

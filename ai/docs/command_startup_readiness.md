# Startup readiness của đường lệnh

Gate 1 BLOCKED sau lượt strict_1. Bằng chứng trong ai/evidence/startup_readiness. Lỗi watchdog lịch sử 304,510 ms vẫn UNRESOLVED.

## Phân biệt các mốc khởi động

Trace bridge_delivery/strict có subscription được tạo ở monotonic 1092,825236893 s. Supervisor hoàn tất publish đầu ở 1097,330818993 s. Callback ROS đầu của bridge bắt đầu ở 1098,481510139 s. Gazebo Publish đầu trả về ở 1098,481637400 s. Watchdog ghi command_receive đầu ở 1098,483028866 s và lease_refresh ở 1098,483217264 s. Các tiến trình có cùng boot ID ea28c212-0d30-44cc-b9fd-3ed571f00fdf.

Có 24 lần publish hoàn tất trước callback ROS đầu. Subscription creation đã xảy ra trước supervisor. Thời điểm endpoint DDS thực sự matching chưa có trong trace. Source bridge SubscriberQoS dùng KeepLast và default reliability khi YAML không khai báo QoS riêng. Supervisor publish depth 1, bridge ROS subscription dùng cấu hình mặc định reliable/volatile tương thích về reliability/durability. Snapshot count không đủ chứng minh matching tại thời điểm publish đầu. Không có chứng cứ để quy 24 lần publish đó cho một cơ chế DDS cụ thể.

Topics hiện hành là ROS /cmd_vel geometry_msgs/msg/Twist và Gazebo /model/robot_aplus/cmd_vel gz.msgs.Twist. Bridge một chiều ROS_TO_GZ. Chính sách arm còn yêu cầu một owner final và một candidate publisher. Trước đây arm đã yêu cầu zero_only vừa nhận trong 300 ms cùng clock/sensor/TF hợp lệ. Tuy nhiên tuổi trạng thái được tính từ callback ROS.

## Lỗi readiness được chứng minh và sửa

Test before_fix.log chứng minh status zero_only có wall=9.6 được callback nhận ở wall=10.0 vẫn cho phép arm. Đây là stale-source status được coi là mới do receipt clock. Bản sửa đọc wall do watchdog phát, yêu cầu đúng một giá trị hữu hạn thông qua phép kiểm khoảng tuổi, sau thời điểm bắt đầu epoch và tuổi tối đa 300 ms. Dấu tương lai, NaN, thiếu dấu, dấu trùng và dấu trước epoch đều bị từ chối. epoch_started_at được cập nhật khi inputs invalidates epoch. Arm dùng thời điểm sau snapshot để đánh giá freshness.

Thay đổi ở command_supervisor.py, ros_policy_inputs.py và ros_command_supervisor.py. Không sửa watchdog hoặc bridge trong lượt này. Sáu test mới kiểm tra delayed status và malformed/old-epoch status. 155 pytest PASS. Test mới chỉ ra lỗi readiness riêng. Nó không giải thích nguyên nhân watchdog expiration lịch sử.

wall của watchdog dùng steady_clock và supervisor dùng monotonic trên cùng WSL kernel. Clock comparability và boot ID được xác minh trong các raw traces của lượt này. Ràng buộc chỉ áp dụng cấu hình mô phỏng trên cùng boot này. Status hiện không mang boot ID hoặc epoch ID toàn cục. Cách đánh dấu epoch dựa trên mốc invalidation ở supervisor. Reset/re-arm end-to-end với bản sửa chưa chạy do lượt strict đầu đã FAIL.

## Phép thử thực tế

verify_policy_navigation.py có tùy chọn --verify-zero-arm dành riêng phase preflight. Nó tạo candidate endpoint nhưng không phát candidate. Sau kiểm tra clock/scan/odom/TF qua supervisor, harness gửi đúng một yêu cầu arm thủ công và lưu explicit_arm.json. Không có vòng tự thử arm. qualification downstream không được arm trong phép thử này, wheel target giữ zero.

strict_1 có watchdog expired trước arm tại age 300,506 ms. Arm request wall 1521,167461197 được supervisor từ chối vì downstream expired. Clock epoch 0, clock publishers 1, clock_pending false, has_inputs true, has_tf true. Chuỗi dừng ngay lượt 1. Chưa có valid-arm PASS trong Gazebo cho bản sửa.

## Giới hạn

Bridge overlay chẩn đoán giữ nguyên cấu hình YAML nominal và semantics Twist. Qualification hiện chỉ có evidence trên overlay này. Chi phí sáu mốc bridge trung bình 1,56–3,41 µs trong microbenchmark cũ. Chưa có đối chứng overhead toàn pipeline trong lượt FAIL mới. Không suy ra nguyên nhân lịch sử từ chi phí logger.

## Chu kỳ chẩn đoán CPU và wall time

Xem runtime_latency_analysis.md cùng ai/evidence/runtime_latency. Đã sửa cách diễn đạt về bridge trong failure startup cũ. 365,655 ms là khoảng giữa callback entry, callback kế tiếp chỉ 0,111 ms. Chu kỳ mới có hai fixture instrumentation và một strict zero-only PASS, explicit arm accepted với status nguồn mới khoảng 23,464 ms. Max lease age strict 206,277 ms. 155 pytest và hai build ROS PASS trên code hiện tại. Nguyên nhân runtime cũ và historical expiration 304,510 ms vẫn UNRESOLVED. Gate 1 BLOCKED cho chuyển động và chuỗi 10-run riêng NOT RUN. Chưa có correction runtime nào được áp dụng.


## Cập nhật qualification và lifecycle

Attempt zero-only mới ở ai/evidence/prearm_qualification_finalized dừng tại run_02: run_01 PASS đầy đủ, run_02 FAIL lifecycle/evidence, run_03–10 NOT RUN. Lease max run_01 114,420 ms, run_02 140,857 ms, không ghi expiration; không nonzero. Run_02 launch return 2, Gazebo orphan và thiếu watchdog summary khiến Gate 1 BLOCKED. Không coi đây là watchdog failure trong armed window. Historical expiration 304,510 ms và publish latency 318,592 ms vẫn UNRESOLVED. Xem evidence_finalization_verification.md. Sau failure, helper cleanup được sửa offline để chờ cả active process group; 161 pytest và hai ROS builds PASS, py_compile/diff check PASS. Không chạy lại integration sau sửa, không commit hoặc motion.

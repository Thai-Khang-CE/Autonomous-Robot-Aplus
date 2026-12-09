# Adapter định vị AMCL cho policy — kiểm chứng hiện hành

Đây là phần tích hợp trong B1b/Stage C-SIM hiện có. Chưa có held-out benchmark. Giữ nguyên neural checkpoints và observation 11D; goal cố định ở map được biến đổi SE(2) sang odom từ AMCL. Gazebo ground truth chỉ dùng đánh giá, không làm đầu vào inference. Hợp đồng thông tin mới có bản đồ, phải công khai khi so sánh với odometry-only/Toy-2D.

## Nguyên nhân cần thay hợp đồng và phạm vi

Hai episode odometry-only 120 s mô phỏng trên physics 2 ms đã an toàn nhưng TIMEOUT. Ở internal goal flag, odom–GT lệch vị trí 0,431 m (SAC), 0,422 m (PPO), GT vẫn ngoài bán kính 0,25 m. Không coi chúng là thành công. Hai functional goal pilot ngắn riêng đã đạt goal; không thay goal của các episode cũ hay tập benchmark.

## Cấu trúc và fail-closed

- `map_localization.py`: inverse SE(2), covariance planar PSD/finite, source/epoch/measurement age, sensor skew và bound motion từ filter correction thực.
- `ros_policy_inputs.py`: cùng contract cho worker và supervisor ở hai tiến trình; opt-in mặc định tắt. TF AMCL postdate 1 s không được coi là measurement tươi. Correction cache giữ reference hợp lệ khi TF history trôi trong trạng thái đứng yên; không biến receipt mới thành correction mới.
- rclpy Jazzy thực tế trả metadata dict **không có publisher GID**. Không vá ROS, không suy GID từ publisher count. Helper C++ read-only dùng `rclcpp::MessageInfo` lấy GID thực, chuyển đầy đủ dữ liệu và monotonic source time qua pipe có queue giới hạn. Helper không có publisher vận tốc. Overflow, lỗi provenance/sequence/boot, helper chết hoặc heartbeat quá 300 ms làm input invalid.
- Missing/invalid localization hard-disarm cả core và ROS arm session. Fresh localization trở lại không auto-arm. Correction jump/source change/reset yêu cầu phiên mới.
- Giữ watchdog 300 ms, heartbeat abort 250 ms, stop 0,85 s. Giới hạn covariance/correction mới là contract ứng viên, không phải chứng nhận capstone.

## Bằng chứng và thất bại được giữ

Gốc: `ai/evidence/map_localization_adapter_20261208/`.

| Kiểm tra | Kết quả và ý nghĩa |
|---|---|
| `localized_zero_01` | FAIL trước arm: thiếu constructor keyword; đã sửa và thêm test constructor ROS thực |
| `localized_zero_02` | FAIL trước arm: rclpy metadata dict không có thuộc tính GID; watchdog giữ zero sau supervisor thoát |
| `actual_ros_dds_metadata.attempt2.json` | FAIL có ích: xác nhận rclpy không cung cấp GID; parser Python đơn thuần không giải quyết identity |
| `cpp_monitor_dds_verification.v2.json` | PASS: GID trùng endpoint thật, source time C++ nằm trong bracket Python MONOTONIC/cùng boot; SIGSTOP helper bị phát hiện stale, cleanup hoàn chỉnh |
| `localized_zero_03` | PASS: arm thật, 94 final zeros, GT drift/yaw 0, 132 helper records liên tục, writer không drop |
| `localized_loss_01` | FAIL trước arm: pose numerical replay hợp lệ nhưng endpoint graph tại callback chưa được ghi; không quy nguyên nhân chắc chắn cho DDS metadata |
| `localized_source_diagnostic_01` | FAIL trước arm: ACK no-motion-update nhưng **không có pose nào tới helper**; helper constructor-ready không chứng minh subscription matched. Không motion, không bypass arm |
| `localized_loss_02` | PASS sau chờ actual subscription match/metadata trước single update: 96 final zeros; SIGSTOP đúng owned AMCL container → hard-disarm 0,120194696 s; localization hồi phục vẫn disarmed >350 ms; no auto-arm, GT drift/yaw 0 |

`localization_subscription_startup.json` ghi native matched counts và graph GID trước yêu cầu cập nhật **duy nhất**. Chúng chỉ điều phối startup; arm vẫn cần actual fresh pose/TF/covariance đúng epoch. Không dùng ACK/counts làm quyền điều khiển. Không tự retry request.

## Regression hiện hành

`regression_native_subscription/`: **632 pytest PASS** (37,67 s), compileall PASS, hai ROS packages build PASS, `git diff --check` PASS, tất cả exit 0. Dùng ROS Jazzy và Python/venv sẵn có, không cài lại. Cảnh báo Matplotlib Axes3D là optional render module, test vẫn PASS. Log, exact commands và exit codes riêng đã lưu. Những kết quả 610/155 trước đó là lịch sử, không thay thế regression này.

## Chuyển động và giới hạn

`ai/evidence/amcl_assisted_motion_20261208/`: moving-stop synthetic 0,5 s / 0,02 m/s, 0,04 rad/s **PASS**, 9 final nonzero, GT drift 0,007020 m; stop GT 0,004569 s / odom 0,030314 s, dưới 0,85 s. SAC 0,8 s **PASS**, 11 final nonzero, GT drift 0,008959 m; stop GT 0,026283 s / odom 0,044296 s. Correlated request, independent abort, endpoint ownership, complete traces và continuous clock guard PASS. Đây chưa phải goal completion.

PPO AMCL-assisted, dài hơn và benchmark: chưa kết luận trong bản ghi này; xem raw outcome được tạo sau đó. Không dùng module smoke test thay cho actual policy acceptance. Historical 304,510 ms expiry, 318,592 ms publish, rclpy RuntimeError cũ vẫn UNRESOLVED theo từng sự kiện; lỗi rclpy metadata mới ở đây là exception khác.

Chưa commit/push/merge; giữ dirty working tree và mọi PASS/FAIL. Các thay đổi AMCL này chưa được freeze vào runtime manifest benchmark.

## Cập nhật thứ tự worker/supervisor

Lần `amcl_assisted_motion_20261208/ppo08_01` FAIL trước khi tạo supervisor/arm. Native worker có 67 TF callbacks nhưng 0 pose callbacks; helper đã matched publisher sau discovery, song AMCL đứng yên không bắt buộc phát lại correction pose. Harness lại chờ applied inference **trước** bước tạo supervisor/cập nhật no-motion: tạo vòng phụ thuộc startup. Không phải PPO inference crash hay kiểm định stop thất bại. Raw và `ppo08_startup_analysis.json` giữ nguyên.

Đã đổi thứ tự: world healthy → supervisor **disarmed** → endpoint ownership → cả worker/supervisor báo actual DDS match và metadata GID ổn định ≥100 ms → **một** no-motion update → applied worker inference thực + supervisor readiness thực → arm rõ ràng. Dịch vụ worker `input_readiness` chỉ chẩn đoán, không inference/publish/arm, không coi matched counts là authorization. Added trace reason cho định vị của worker.

`regression_worker_order/`: **633 pytest PASS**, compileall, 2 ROS builds, diff-check PASS. `localized_loss_03` PASS trên source này: 102 final zero, GT drift/yaw 0, AMCL SIGSTOP → disarm 0,161747 s và không auto-arm sau recovery. Đây là rerun mới, không ghi đè các failures.

`amcl_assisted_navigation_20261208/clock_record_collision.json`: wrapper đầu FAIL trước ROS/Gazebo do trùng label clock immutable. Đã sửa riêng tên attempt/clock label; không thay safety, không đè file cũ. Motion rerun dùng `_02` và được báo riêng theo outcome thực tế.

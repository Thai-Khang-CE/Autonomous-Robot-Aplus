# Xác minh chuyển động ngắn B1b trên cấu hình UDP loopback

## Quyết định

**PASS cho chuỗi kiểm định có giới hạn** gồm preflight, dừng từ xung xác định, SAC và PPO. Phạm vi là Gazebo `motion_safety_fixture`, supervisor qua UDPv4 loopback và quy trình đóng fixture từ thread update. Các lần thử giữ ngưỡng watchdog 300 ms và ngưỡng dừng 0,85 giây. Đây là kết quả của chuỗi kiểm định; nghiệm thu chính thức toàn bộ B1b, điều hướng dài và benchmark Stage C chưa được xác nhận.

## Cấu hình và kiểm tra trước chuyển động

- Thêm pha `moving_stop` dùng cùng startup, kiểm tra quyền publisher, cấu hình DDS, đồng hồ và watchdog như preflight. Xung chỉ qua `/cmd_vel_policy`, với biên 0,02 m/s và 0,04 rad/s. GID của publisher xung và sau đó của mỗi worker được đối chiếu với endpoint hiện tại. Chỉ supervisor được phát lệnh cuối.
- Dùng preflight mới khớp fingerprint sau thay đổi harness và source worker. Đồng hồ epoch 0, tuổi lệnh lớn nhất của preflight 101,508 ms. ROS/Gazebo arm tường minh trong đúng fixture. Abort độc lập được khởi động trước yêu cầu arm. Cửa sổ được tính từ thời điểm gửi yêu cầu arm, với stop chủ động ở mục tiêu 0,78 giây và kiểm tra tối đa 0,8 giây. Abort dự phòng gọi dịch vụ Gazebo trực tiếp.
- Mỗi phiên xác minh robot thực sự dịch chuyển và dừng có tương quan sự kiện. Thời gian tính từ yêu cầu stop đến mẫu đầu của trạng thái đứng yên được xác nhận qua cửa sổ 0,20 giây mô phỏng. Simulator còn chạy trong lúc quan sát đứng yên. Sau đó mới dùng cơ chế đóng fixture sạch.

## Kết quả cuối

| Phép thử | Trạng thái | Cửa sổ (s) | Dừng Gazebo / odometry (ms) | Tuổi lệnh watchdog lớn nhất (ms) | Kết quả chuyển động |
| --- | --- | ---: | ---: | ---: | --- |
| Xung xác định | PASS | 0,781093 | 19,013 / 34,897 | 108,652 | 14 lệnh cuối khác zero, có dịch chuyển trước stop |
| SAC | PASS | 0,780713 | 17,362 / 27,621 | 106,814 | 13 lệnh cuối khác zero, 0,800000 → 0,793557 m tới đích |
| PPO | PASS | 0,781063 | 5,518 / 22,938 | 126,498 | 13 lệnh cuối khác zero, 0,800000 → 0,793617 m tới đích |

Cả hai policy tiến về mục tiêu, chưa chạm tiêu chí tới đích. Bao phủ va chạm từ contact sensor, điều hướng dài, và thử lại sensor loss hoặc inference timeout trên cấu hình này là **NOT RUN**. Các thử nghiệm ngắn không dùng để tính tỷ lệ thành công.

## Lỗi bằng chứng và sửa

SAC lần đầu chạy trên cấu hình loopback có chuyển động, dừng sau 19,030 ms theo Gazebo và 20,201 ms theo odometry. Validator trả **FAIL** vì thấy 4.713 dòng trong file supervisor trong khi summary supervisor báo 4.653 dòng. Phân loại theo PID xác minh 4.653 thuộc supervisor và 60 thuộc worker. Worker đã kế thừa đường dẫn trace của parent. Raw và validator thất bại ở `../evidence/b1b_loopback_motion_qualification/sac/`.

Bản sửa cấp đường dẫn `worker.jsonl` riêng và hoàn tất trace worker trong shutdown. Validator kiểm tra PID, boot ID, số record, summary riêng, zero sau stop và thoát Gazebo sạch. Lượt kiểm định lại dùng preflight và chạy lại xung trước khi vào SAC/PPO. SAC cũ vẫn FAIL về bằng chứng. Lần hết lease 304,510 ms lịch sử vẫn giữ kết quả riêng.

## Bằng chứng

- `../evidence/b1b_loopback_motion_qualification/separated_traces/`: `preflight`, `moving_stop`, `sac`, `ppo`. Mỗi thư mục có manifest, trace, validator, lệnh cuối, odometry, pose và timeline. Hash checkpoint SAC `9410c0cdd7c226fa459f6b49dfd46e9e13285abfca66959c0d5b8c0d160a3f54`, PPO `0c4f66119aa1ad32b08a89e192f206de455d395fc8a3a02cf201c4cb0ba420b5`.
- `../evidence/b1b_loopback_motion_qualification/regression/`: pytest, build, py_compile, diff check và exit code hiện tại.

Hồi quy cuối: 210 pytest PASS, hai package ROS build PASS, py_compile PASS, git diff --check PASS. Git `feat/gazebo-policy-adapter` ở `8d421dd0944b6ee0d47b216ff4b2f2617ccaa158` với 14 mục tracked chỉnh sửa, 86 mục untracked và không có staged diff. Xem `final_assessment.json` để đối chiếu trạng thái đầy đủ.

## Rà soát sau khi chạy

Đã gửi số liệu và cả lần SAC FAIL về trace tới cuộc chat dự án. Ý kiến rà soát đồng ý đánh giá kỹ thuật chuỗi giới hạn là PASS trong đúng fixture, profile và giới hạn đã thử. Nhận xét này không được dùng thay cho các validator hay nghiệm thu chính thức.

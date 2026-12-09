# Sửa validator trước khi tiếp tục chuỗi

Lượt run_01 harness exit 0. Validator v1 FAIL vì yêu cầu missing_command ngay ở timer đầu sau explicit arm. Đây là điều kiện do phép thử mới đặt thêm, không phản ánh CommandSafetySupervisor._feedback_fault hiện có. Source yêu cầu scan/odom.received_at > armed_at, nên stale_feedback ở các tick chờ sample sau arm là trạng thái fail-closed dự kiến. Trong raw trace run_01, stale_feedback xuất hiện ở 1,705; 44,877 và 95,611 ms, sau đó missing_command ở 147,621 ms, dưới tuổi freshness 300 ms.

Không đổi source supervisor, threshold, clock, bridge, world, observation window hoặc lệnh chạy. Validator v2 cho phép đoạn chờ post-arm ban đầu tối đa 300 ms, đúng ControlLimits.max_sample_age hiện có, sau đó bắt buộc missing_command liên tục cho hết cửa sổ. Mọi trạng thái watchdog fault vẫn FAIL. Không coi đoạn stale_feedback về sau là bình thường.

validator_v1.py, outcomes_validator_v1.json, runs_validator_v1.csv, frozen_manifest_validator_v1.json và run_01/validation_error.log giữ nguyên FAIL của validator cũ. Rerun validation v2 trên cùng raw evidence được lưu riêng. Không chạy lại integration run_01. Mọi run trong chuỗi sẽ được đánh giá cùng validator v2. Manifest revision ghi nhận duy nhất validator thay đổi, các source/binary/config còn lại phải khớp. Run_02 trở đi dùng cùng source/binary và tham số run_01, không retry test hay arm.

## Kết quả đánh giá lại

Validator v2 vẫn FAIL tại phép kiểm trace completeness: launch.log không có watchdog_trace_summary dropped=0 và không có process finished cleanly của Gazebo. Không tiếp tục chuỗi. Lượt 2–10 giữ NOT RUN. Phần kế hoạch dùng v2 cho các lượt sau ở trên chưa được thực thi. Bản sửa classifier không làm run_01 thành PASS.

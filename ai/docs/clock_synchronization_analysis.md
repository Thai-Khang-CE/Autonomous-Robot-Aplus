# B51–B52: phân tích đồng bộ đồng hồ

HEAD ban đầu e08c157, nhánh feat/gazebo-policy-adapter. Giữ nguyên thay đổi .gitattributes, ba báo cáo B45–B50 và ai/evidence/controlled_policy_navigation/sac_080/worker.log. SAC trước đó FAIL trước arm với invalid_clock rồi clock_rewound; không phát lệnh khác 0 và không chuyển động. Lần ấy không thu clock thô, nên không thể truy nguyên PID publisher lịch sử.

Kiến trúc: simulation.launch.py chạy Gazebo, bridge một chiều /world/aplus/clock sang ROS /clock; robot_state_publisher và bridge dùng use_sim_time=true. Worker và supervisor dùng monotonic clock cho hạn an toàn, subscribe ROS clock để đánh giá stamp cảm biến. Trước sửa, worker khởi động trước Gazebo; lỗi clock lùi bị latch vĩnh viễn. Log Gazebo ở lần SAC có cảnh báo thêm publisher /clock, trái với log fixture đơn nguồn.

| Fixture | Nguồn | Quan sát |
|---|---|---|
| single_source2 | 1 ROS publisher; 6.606 mẫu | 0 bước lùi |
| duplicate_monitored | tối đa 2 ROS và 2 Gazebo publisher; 6.779 mẫu ROS | 239 bước lùi ROS; epoch 243; sau khi dừng launch thứ hai, count về 1 |
| reset_clean | 1 ROS và 1 Gazebo publisher; 20.683 mẫu ROS | Gazebo world clock 1.501 về 0.0 s; epoch 1; ROS clock không cho mẫu lùi |

Mỗi mẫu thô có thời điểm nhận monotonic và thời gian mô phỏng. gazebo_clock_fields.csv ghi riêng Gazebo sim, real, system; topology.json ghi endpoint ROS và số publisher Gazebo; events.json ghi launch, dừng và yêu cầu reset. Chỉ tính hiệu giữa timestamp cùng miền. Gazebo topic_info phần tử 0 là publisher, đã kiểm với gz topic -i; bản dụng cụ đầu ghi nhầm subscriber được giữ ngoài repo để truy vết, không dùng cho kết luận.

**Kết luận có chứng cứ:** hai Gazebo cùng partition tạo nhiều nguồn clock và bước lùi, phù hợp cảnh báo lần SAC. Vì lần SAC không có raw topology, không thể xác nhận PID gây lỗi lịch sử. Reset là nguyên nhân độc lập: ROS bridge có thể không chuyển tiếp mẫu 0 mà subscriber nhận được, trong khi Gazebo clock lùi. WorldControl Python request timeout sau 3 s, nhưng raw world clock chứng minh reset xảy ra sau đó; timeout không chứng minh reset thất bại.

Nguồn thô và checksum: ../evidence/clock_recovery/. FAIL SAC gốc: ../evidence/controlled_policy_navigation/. Không có thử chuyển động.

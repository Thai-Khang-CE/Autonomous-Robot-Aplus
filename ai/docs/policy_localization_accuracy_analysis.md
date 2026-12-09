# Sai lệch localization trong điều hướng policy

Hai episode validation trên profile physics 2 ms / LiDAR 20 Hz đã hoàn tất đủ 120 s mô phỏng, stop an toàn và trace đầy đủ. **Runtime/safety PASS; navigation TIMEOUT** cho cả hai. Không ghi thành công từ internal goal flag.

| Policy | Odom distance ở lần đầu goal_reached (m) | GT distance đồng thời (m) | Lệch vị trí SE(2) (m) | GT distance cuối (m) |
|---|---:|---:|---:|---:|
| SAC | 0,248449 | 0,569720 | 0,431228 | 0,569797 |
| PPO | 0,247731 | 0,515605 | 0,422344 | 0,515670 |

Biến đổi odom → world dùng pose xuất phát thực đã ghi; không offset goal. Goal/candidate/checkpoint giữ nguyên. Numerical 2D giả định pose chính xác, nhưng adapter hiện dùng wheel odometry. Sai lệch được xác nhận; chưa đủ dữ liệu joint/contact để quy cơ chế riêng cho slip, wheel geometry hay frame calibration. Thân, joint origin, reference point và công thức differential-drive phải được audit trước thay physics/calibration.

## Phương án tiếp theo

Giữ odometry-only làm baseline âm; cân nhắc adapter localization-assisted có phiên bản mới dùng map_server+AMCL sẵn có và cùng fixed map goal. Đây là thay đổi hợp đồng thông tin: policy không dùng global planner, nhưng localization có map. Nếu được triển khai, phải công khai khác biệt đó, dùng cùng khởi tạo/map/limits cho Nav2 và DRL, và freeze trước held-out. Không thay mạng/checkpoint, không đưa GT vào inference.

TF receipt tươi không đủ chứng minh localization correction tươi. Source Jazzy `amcl_node.cpp` (tag 1.3.14 có trong archive cục bộ) gửi transform với stamp scan + transform_tolerance và có nhánh tái phát transform cũ. Cần theo dõi nguồn/process, measurement stamp, filter correction/pose/covariance và epoch; supervisor phải kiểm tra độc lập dependency mới, không chỉ worker. Source đối chiếu: [Jazzy AMCL](https://api.nav2.org/nav2-jazzy/html/amcl__node_8cpp_source.html).

Phản biện ngoài đã được gửi và đọc trong đúng Chrome profile nvviet05@gmail.com, đúng conversation người dùng chỉ định, bằng skill `orca-computer-use`. ChatGPT chỉ phản biện báo cáo, không đọc độc lập repo/raw traces, không có quyền phê duyệt. Request và response UI snapshots lưu `ai/evidence/policy_navigation_physics2ms_20261208/advisory_review_*.txt`. Source/measurements thực tế mới là cơ sở quyết định.

AMCL-assisted implementation và fault qualification hiện **NOT RUN**; chưa gán PASS từ đề xuất. Không mở held-out chỉ vì TF nhìn hợp lệ.

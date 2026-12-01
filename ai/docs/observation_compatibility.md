# A02 — Tương thích observation giữa 2D và LaserScan

`ScanPreprocessor` nhận bản biểu diễn thuần Python của LaserScan, pose phẳng và goal đã về cùng một frame. Cả adapter lẫn `Navigation2DEnv` dùng chung công thức trong `navigation_contract.py`. Giữ cấu hình huấn luyện hiện tại trong `ai/configs/environment.yaml`.

| Thành phần | Quy tắc áp dụng |
|---|---|
| Phần tử 0–7 | Tám hướng 0°, 45° … 315° CCW so với thân xe, bắt đầu từ phía trước. Chọn tia gần nhất theo góc tuần hoàn; nếu hai tia đồng hạng hoặc hai đầu seam trùng hướng, dùng range ngắn hơn. Range chặn ở 3,5 m rồi chia 3,5 m. |
| Phần tử 8 | Khoảng cách goal Euclid chia đường chéo world 2D `6√2`, chặn ở 1. |
| Phần tử 9–10 | Sin rồi cos của bearing goal tương đối với yaw của pose, dùng hàm geometry có sẵn. |
| Kiểu và bounds | ndarray shape `(11,)`, float32. Range và goal distance trong [0,1]. Sin/cos trong [−1,1]. |

Góc scan tính từ `angle_min + i × angle_increment`, sau khi cộng yaw mounting. Hỗ trợ cả hướng scan tăng và giảm. Yêu cầu coverage toàn vòng với độ phân giải đủ cho tám hướng. Nếu có `angle_max`, đối chiếu với tia cuối. Frame scan phải khớp mounting đã khai báo. Pose và goal phải cùng frame. Caller chịu trách nhiệm TF đúng thời điểm và pose của đúng thân robot. Xacro hiện đặt LiDAR cùng gốc XY với `base_link`. Mount lệch XY bị từ chối vì thay đổi occlusion; phép quay yaw thuần được hỗ trợ.

Mọi NaN, −Inf và range ngoài giới hạn khai báo khiến snapshot không hợp lệ. +Inf mặc định cũng bị từ chối. Chỉ bật quy ước +Inf là no-return khi đã xác minh producer. Khi bật, chuyển +Inf thành `range_max` trước chuẩn hóa. Không lấy min cả sector cho policy vì điều đó có thể làm đổi phân phối của tám tia đơn trong 2D. Một collision guard riêng xét tất cả các beam.

## Bằng chứng

- Unit test tạo scene và pose 2D có vật cản, sinh scan 360 tia và đối chiếu đủ 11 phần tử với output của `Navigation2DEnv` với sai số tuyệt đối 1e−7. Các ca khác kiểm tra scan đảo chiều, yaw mount, seam, dữ liệu lỗi và frame không khớp.
- 800 bước 2D với 5 seed reset [0–4], action RNG seed 22, 160 bước mỗi seed. Hash của stream gồm byte observation, reward, terminal/truncation và pose khớp giữa main và feature. Hai lượt đều có 12 lần reset sau terminal. SHA-256 `1d5b435fdd1d82cf1547ad72216d6467628f3e3159b84c50d276843e7e515e4e`. [Phạm vi kiểm thử](integration_readiness_report.md)
- Replay scan Gazebo 360 mẫu cho observation hợp lệ và cả hai checkpoint dự đoán được. Pose và goal giả lập trong replay. [Chi tiết input và kết quả](policy_runtime_verification.md)

Sai khác còn lại gồm kích thước bước góc khoảng 1°, chiều cao mặt phẳng quét, range gần 0,08 m, va chạm 3D và geometry/hình dạng vật cản. Chưa xác minh tương đương phân phối hoặc tác động đến success/collision khi chạy Gazebo. Nếu mount có lệch XY hay scan thiếu coverage, giữ fail-safe trước khi có thiết kế mapping được kiểm chứng riêng.

# Ứng viên Nav2 RPP cho validation — thiết kế dự kiến

## Quyết định

Đây là một cấu hình **dự kiến cho validation-only**, dùng RPP làm baseline cổ điển riêng. Đây **không phải** bản sửa MPPI, không phải thay đổi đã được chọn, và chưa chứng minh robot có thể tới goal. Chưa chạy ROS, Gazebo hay tests với cấu hình này.

MPPI run cũ ghi lệnh trung bình thấp tại `/cmd_vel_nav_candidate`, nhưng chưa quan sát riêng raw output của controller, velocity smoother và collision monitor. Vì vậy nguyên nhân nội bộ Nav2 vẫn **UNRESOLVED**. RPP được đề xuất để tạo một baseline controller khác có thể so sánh trên validation, không để che lấp hoặc tuyên bố đã giải quyết lỗi MPPI.

## Cấu hình ứng viên

File `rpp_candidate_params.yaml` được tạo theo nghĩa vụ copy cấu hình từ `ai/configs/stage_c/nav2_params.delivery_margin_candidate.yaml`, sau đó thay đúng controller plugin/parameters và goal tolerance.

- Controller: `nav2_regulated_pure_pursuit_controller::RegulatedPurePursuitController`, phiên bản ROS Jazzy/Nav2 1.3.14.
- Global planner vẫn là NavFn; map, AMCL, costmaps, BT, collision monitor, velocity smoother, route và các thành phần khác được giữ nguyên về semantic config.
- AMCL update thresholds giữ nguyên: `update_min_d=0.02 m`, `update_min_a=0.04 rad`. Noise alpha parameters cũng không thay đổi.
- Smoother timeout vẫn 0.2 simulation seconds; các giới hạn giữ `v≤0.07 m/s`, `|w|≤0.15 rad/s`, `a_linear≤0.12 m/s²`, `a_angular≤0.6 rad/s²`.
- Goal checker xy tolerance được đặt ở 0.25 m để khớp tiêu chí episode đang dùng; yaw tolerance giữ nguyên.
- Command chain vẫn giữ collision monitor → `/cmd_vel_nav_candidate` → supervisor → final `/cmd_vel` → downstream watchdog. Không tạo đường command mới hay bỏ supervisor.

Candidate có SHA-256 `dff4bbf1d1b2a88a129a462215619adbfd34e3ab5285abbad7ffb8a4d10a6e13`. Nó hiện chỉ nằm trong evidence directory; không thay `ai/configs`, runtime source hay frozen plan v7.

## Lựa chọn RPP và ràng buộc tốc độ

Các RPP parameter names được đối chiếu với 30 khai báo trong copied Nav2 1.3.14 `parameter_handler.cpp`; YAML parse và source-key match đều PASS.

- `desired_linear_vel=0.07` đặt desired speed không vượt giới hạn candidate.
- `allow_reversing=false`; `use_rotate_to_heading=true`.
- `rotate_to_heading_angular_vel=0.15 rad/s`, `max_angular_accel=0.6 rad/s²`; ngưỡng xoay theo heading là 0.785 rad.
- Curvature regulation bật với `regulated_linear_scaling_min_radius=0.5 m` và `regulated_linear_scaling_min_speed=0.0`.
- Cost regulation và RPP collision detection được giữ bật theo semantics Nav2 1.3.14; các costmap/collision-monitor cấu hình ngoài RPP không đổi.
- Approach scaling bắt đầu ở 0.6 m với `min_approach_linear_velocity=0.0`.

Copied 1.3.14 source định nghĩa curvature constraint như sau: nếu bán kính đường cong `R < 0.5` m, phần tốc độ do curvature bằng `v_raw * R / 0.5`; nếu `R >= 0.5` m thì constraint không giảm raw speed. Với `v_raw = 0.07` m/s, ví dụ `R = 0.25` m cho trần curvature 0.035 m/s; `R = 0.5` m cho 0.07 m/s. Min regulated speed bằng zero nên không đặt sàn dương để đẩy lệnh lên.

Implementation 1.3.14 chọn min giữa cost-regulated và curvature-regulated speed, sau đó max với min regulated speed. Vì min speed là zero nên bước này không thể nâng lệnh. Approach constraint trả `min(constrained_speed, scaled_approach_speed)`, nên cũng không nâng constrained speed. Cuối cùng RPP clamp tuyến tính về khoảng từ zero đến `desired_linear_vel`. Các giới hạn smoother và supervisor vẫn là lớp chặn bên ngoài. Đây là phân tích code tĩnh, chưa phải bằng chứng runtime.

## Nguồn và phạm vi tương thích

- Installed package: `ros-jazzy-nav2-regulated-pure-pursuit-controller 1.3.14-1noble.20261109.090520`.
- Đã dùng copied source tương ứng 1.3.14 trong `ai/evidence/nav2_controller_review_20261209/`: `parameter_handler.cpp`, `regulated_pure_pursuit_controller.cpp`, `regulation_functions.hpp`.
- Chỉ tham chiếu source/package 1.3.14; không chọn parameter từ Nav2 Rolling.
- Cấu hình gốc là delivery-margin candidate SHA `d04148c6e66a107c56e7fbe0a12ff20ad455b111d4b425102a82ecb69b159071`.
- Kiểm tra semantic diff: ngoài FollowPath plugin/parameter block và goal checker xy tolerance .24 → .25, tất cả node/component config giữ nguyên. Planner vẫn là NavFn, AMCL thresholds .02/.04, smoother timeout/caps và command safety chain giữ nguyên.

## Giới hạn và điều kiện trước khi dùng

1. Candidate chưa được load hoặc chạy; tương thích runtime chỉ được xác nhận tĩnh qua package version, parameter source key match và YAML parse.
2. Chỉ đánh giá trên validation scenarios. Không dùng kết quả validation để chọn/tune rồi báo như held-out performance.
3. Nếu chọn candidate cho protocol, phải cập nhật working protocol, đưa file vào đường dẫn config được freeze, ghi SHA/version/plugin/tolerance/AMCL/safety chain trong immutable experiment plan. C2 plan v7 và held-out evidence hiện tại không được sửa.
4. Nav2 dùng map và AMCL; PPO/SAC có contract observation khác. Báo cáo so sánh phải công bố bất đối xứng thông tin và bảo đảm goal criterion/AMCL configuration được định nghĩa nhất quán trước benchmark mới.
5. Nếu candidate được adopt làm Nav2 baseline cho held-out protocol sau validation, cần tạo freeze/plan mới trước mọi held-out execution; không thay config ngược vào run hoặc plan đã chạy.
6. Không có claim về goal success, tốc độ, va chạm, benchmark hay release readiness trước khi thu được runtime evidence.

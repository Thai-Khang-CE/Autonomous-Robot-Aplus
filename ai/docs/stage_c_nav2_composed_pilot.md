# Stage C-SIM — profile pilot Nav2 và đồng bộ lệnh

Ngày 2026-12-07. Branch feat/gazebo-policy-adapter, HEAD 8d421dd0944b6ee0d47b216ff4b2f2617ccaa158.

## Cấu hình và phạm vi

- Thử Nav2 composition bằng container isolated của ROS 2, giữ cùng planner, controller, tham số, lifecycle nodes và topic remapping. Supervisor ROS và watchdog Gazebo vẫn độc lập. Composition là tùy chọn riêng đã được ghi vào result, chưa bật mặc định. [Nav2 Jazzy về composition](https://docs.nav2.org/jazzy/tutorials/general_tutorials/adding_a_nav2_task_server/).
- Một bản sao world pilot dùng bước vật lý 2 ms và chỉ thay thời gian bước. LiDAR 30 Hz được giới hạn ở world validation Stage C. Bản đóng băng benchmark giữ nguyên. Bản world, map, manifest và wrapper nằm trong thư mục evidence. Pilot giữ giới hạn 0,02 m/s, ±0,04 rad/s và đích cách 0,60 m.
- Cửa sổ zero-only yêu cầu đủ 15 s và dữ liệu không quá 300 ms. Native Gazebo abort được chuẩn bị từ tiến trình riêng trước khi báo ready và được probe ở trạng thái disarmed. Watchdog 300 ms, abort heartbeat 250 ms, dừng 0,85 s giữ nguyên.

## Các gate đã chạy

| Run | Kết quả |
|---|---|
| composed_zero | FAIL trước arm. Upstream launch cần True/False cho biểu thức Python. Đã sửa tương thích Jazzy và giữ log cũ. |
| composed_bool_zero | FAIL trước downstream arm. Observer đã thấy clock nhưng topology probe độc lập của supervisor chưa trả kết quả. |
| composed_readiness_zero | Supervisor và watchdog arm sau khi đọc readiness trực tiếp. FAIL scan stale. |
| composed_native_abort_zero | Native abort chốt watchdog khoảng 80 ms sau trigger. Phiên vẫn FAIL TF map → odom cũ khoảng 311 ms. |
| composed_step2ms_zero | Khoảng cách scan trung vị 96 ms, so với khoảng 145 ms trong phiên 1 ms gần trước. Vẫn FAIL TF quá 323 ms. Dữ liệu là các phiên tuần tự và không đủ để quy riêng thay đổi physics gây toàn bộ cải thiện. |
| composed_step2ms_30hz_zero | PASS 15 s. Max gap native scan 186,7 ms, ROS scan 174,5 ms, TF map → odom 204,9 ms. Lệnh cuối và pose đều zero. |
| arc_left và arc_right | PASS moving-stop cùng world/scan. Gazebo lần lượt 19,75 và 18,64 ms, odometry 64,31 và 42,30 ms. Không có lệnh nonzero sau deadline. |
| nav2_pilot | FAIL. Tiến 0,139 m theo ground truth, cách đích 0,461 m lúc quan sát cuối trước lỗi, chưa vào vùng 0,25 m. Một lệnh thật đi trước clock observer 6 ms làm adapter dừng. |
| clock_barrier_zero | PASS 15 s sau sửa. Max gap native scan 86,5 ms, ROS scan 88,0 ms, TF map → odom 84,3 ms. |

## Lỗi timestamp pilot đầu tiên

Adapter nhận lệnh stamp 32,660 s ở wall 154684,991838. Observer đang ở 32,654 s và ghi nhận clock 32,660 s vào wall 154685,004821, trễ khoảng 13 ms so với giao nhận lệnh. Các stamp cùng epoch. Adapter cũ từ chối ngay và không chuyển tiếp lệnh bị lỗi. Native abort được Gazebo xác nhận khoảng 96 ms sau failure event, snapshot ghi vận tốc cuối bằng zero. [Lệnh Nav2 gốc](../evidence/stage_c_nav2_composition_20261207_01/nav2_pilot/nav2_commands.csv), [trajectory gốc](../evidence/stage_c_nav2_composition_20261207_01/nav2_pilot/episode_trajectory.csv).

Adapter mới chỉ giữ một lệnh có stamp đi trước clock tối đa 20 ms mô phỏng trong cửa sổ chờ nhỏ hơn 50 ms monotonic. Lệnh chỉ được xem xét lại khi chính clock đã đi tới stamp. Lệch epoch, quá hạn hoặc có yêu cầu chồng lấn bị từ chối. Vẫn kiểm tra tuổi dữ liệu 300 ms và giới hạn vận tốc. Các test replay gồm clock tiếp tục, clock rewind và timeout. Readiness trước arm dùng dịch vụ chỉ đọc của supervisor và vẫn gọi arm rõ ràng đúng một lần. [Hồi quy 339 test](../evidence/stage_c_nav2_composition_20261207_01/pytest_clock_barrier_full.log).

Container Nav2 báo SIGSEGV trong thời gian cleanup của pilot đầu tiên, sau khi abort đã chốt. Lỗi teardown được giữ nguyên và nguyên nhân chưa xác định. [Log Nav2](../evidence/stage_c_nav2_composition_20261207_01/nav2_pilot/nav2_launch.log).

## Pilot run sau đồng bộ clock

Lần nav2_pilot_clock_barrier xử lý 3.206 lệnh Nav2 và không ghi lệnh bị từ chối. Robot đi 0,37390 m theo trajectory, dừng với khoảng cách đích ground truth 0,253228 m. Cấu hình nghiệm thu yêu cầu tối đa 0,25 m rồi giữ yên 1 giây mô phỏng. Supervisor dừng ở bán kính 0,25 m tính theo odometry, trong khi ground truth vẫn ở ngoài. Tới hết giới hạn 180 giây wall, simulator mới đạt 109,986 s kể từ boot world, chưa đủ 120 s mô phỏng của cả episode. Wrapper kết thúc exit 137 trong cleanup. Đây là lượt pilot chưa hoàn thành với abort theo giới hạn wall, không phải policy timeout 120 s hoặc thành công. [Trajectory](../evidence/stage_c_nav2_composition_20261207_01/nav2_pilot_clock_barrier/episode_trajectory.csv), [failure event](../evidence/stage_c_nav2_composition_20261207_01/nav2_pilot_clock_barrier/failure_event.json).

Đã đặt bán kính nội bộ Nav2/ROS safety goal của một cấu hình pilot riêng ở 0,24 m. Chọn dư 10 mm so với sai lệch khoảng 3,2 mm quan sát được, giữ điều kiện ground truth 0,25 m. Giá trị chỉ được chuyển vào đúng topic safety goal riêng của Nav2. Cấu hình PPO/SAC mặc định giữ nguyên. [Tham số pilot](../evidence/stage_c_nav2_composition_20261207_01/nav2_pilot_goal_margin.json).

Phiên margin_zero đầu FAIL trước arm. Probe đồng bộ trong runner chờ 1,5 s; callback watchdog của observer dừng nhận dữ liệu trong khoảng đó trong khi Gazebo tiếp tục tăng hơn 1 s mô phỏng. Watchdog vẫn zero_only, chưa có bằng chứng E-stop bị chốt. Runner sau sửa lấy xác nhận read-only probe của tiến trình abort độc lập từ ready receipt đã xác minh. Phiên margin_native_ready_zero PASS 15 s với max gap scan Gazebo 86,1 ms, ROS 81,7 ms và map → odom 81,4 ms. [Kết quả mới](../evidence/stage_c_nav2_composition_20261207_01/margin_native_ready_zero/result.json).

## Pilot đạt đích và sự cố teardown

Run nav2_pilot_margin **PASS** theo ground truth, exit 0. Sau 65,374 s mô phỏng tính từ arm, robot cách đích **0,243628 m**, đứng yên **1,012 s mô phỏng** và đi tổng **0,386741 m**. Không ghi contact. Phép xác minh dừng ghi **8,353 ms theo Gazebo** và **19,268 ms theo odometry** từ terminal trigger, không có lệnh nonzero sau trigger. Có 1.937 lệnh Nav2 được chấp nhận, 0 từ chối và 0 defer. Nhánh defer được xác minh qua replay/test, không được kích hoạt trong lần PASS này. [Kết quả](../evidence/stage_c_nav2_composition_20261207_01/nav2_pilot_margin/result.json), [trajectory](../evidence/stage_c_nav2_composition_20261207_01/nav2_pilot_margin/episode_trajectory.csv), [tóm tắt máy đọc](../evidence/stage_c_nav2_composition_20261207_01/successful_pilot_summary.json).

**FAIL teardown:** container Nav2 báo SIGSEGV sau khi robot đã đứng yên. Lần xác minh zero-only kế tiếp chỉ gửi SIGINT cho launch owner qua pidfd, vẫn tái hiện lỗi. Vì vậy gửi tín hiệu cả process group không giải thích đầy đủ lỗi. Native abort và dừng trong thời gian yêu cầu vẫn được quan sát. Không còn tiến trình sống thuộc phiên teardown được kiểm tra. Tiến trình sót từ lần launch lỗi ban đầu đã được dọn riêng sau khi đối chiếu PID, thời gian khởi tạo và partition. [Teardown zero-only](../evidence/stage_c_nav2_composition_20261207_01/nav2_launch_owner_zero/nav2_launch.log), [cleanup receipt](../evidence/stage_c_nav2_composition_20261207_01/nav2_launch_owner_zero/nav2.cleanup.json).

**Quyết định:** gỡ được blocker để Nav2 hoàn thành một pilot có giới hạn. Stage C chưa hoàn thành. Cổng benchmark hàng loạt còn **BLOCKED** bởi cleanup Nav2 và thiếu pilot PPO/SAC trên profile đã xác minh. Toàn bộ 300 scenario held-out và các kết quả lỗi được giữ nguyên. Không có số liệu tỷ lệ thành công benchmark. Nguyên nhân lịch sử watchdog 304,510 ms và publish 318,592 ms vẫn chưa xác định.

[Build cuối](../evidence/stage_c_nav2_composition_20261207_01/build_scan_cadence.log) · [Regression cuối](../evidence/stage_c_nav2_composition_20261207_01/pytest_completed_pilot.log) · [Git status](../evidence/stage_c_nav2_composition_20261207_01/git_status.txt).

## Cập nhật teardown và pilot PPO/SAC — 2026-12-07

Teardown Nav2 trên cấu hình pilot đã PASS zero-only hai lần sau khi dùng bản vá Jazzy lifecycle manager và giữ thư viện behavior trong vòng đời container. Lần source chính thức xác nhận mã thoát container 0 và 427 lệnh cuối đều zero. Trong hồ sơ cũ, PPO và SAC đã chuyển động rồi dừng khi hết 120 s mô phỏng, cả hai chưa đạt đích. PPO dừng ở vùng goal theo odometry dù ground truth còn cách 0,521 m. SAC bị supervisor từ chối scan `+Inf` do cấu hình no-return khác worker, đã đồng bộ và xác minh replay. Lượt này chỉ chạy zero-only. Gate benchmark vẫn BLOCKED vì còn xác minh pilot chính xác theo ground truth và độ ổn định heartbeat nhiều phiên. [Báo cáo và raw evidence](stage_c_nav2_cleanup_and_policy_feedback.md).

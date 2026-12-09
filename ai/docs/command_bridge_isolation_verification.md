# Tách bridge lệnh và xác minh lại B1b

Harness chỉ áp dụng cấu hình này trong `motion_safety_fixture`. Bridge lệnh mới chạy riêng, chỉ chuyển `/cmd_vel` từ ROS sang `/model/robot_aplus/cmd_vel` bằng Fast DDS UDPv4 loopback. Feedback và LiDAR vẫn có bridge riêng. Watchdog giữ quyền duy nhất gửi lệnh tới controller qua `/model/robot_aplus/guarded_cmd_vel`. Gate kiểm tra tiến trình bridge thuộc launch, tên node, GID endpoint ROS, socket loopback và sự vắng mặt của SHM trong hai tiến trình đường lệnh. Fingerprint gồm cả executable bridge đã cài, hai cấu hình bridge, watchdog, supervisor và fixture.

## Hai khoảng trống khác nhau trên cấu hình cũ

- Lần khởi động SAC để kiểm tra khôi phục ghi watchdog hết hạn ở **300,092 ms**. Sáu lần supervisor publish trả về trong khoảng trống callback bridge **315,653 ms**. Trace xác định được đoạn nằm giữa publish trả về và bridge callback. DDS arrival và lập lịch executor chưa phân biệt được trong lần đó. [Dòng thời gian đã lưu](../evidence/b1b_fault_closure/with_recovery/timeout/causal_timeline.json)
- Lần chẩn đoán LTTng có worker disarmed ghi hết hạn **300,580 ms**, khoảng **300,507 ms** sau lần refresh cuối và gần 20 giây trước yêu cầu dọn worker. Trong khoảng này không có publish trả về, `rmw_take` thành công của subscription lệnh hay callback bridge. Supervisor timer 509 kéo dài **382,028 ms**, khoảng **377,627 ms** nằm trước publish trong bước snapshot và cảnh báo. Publish 511 mất **0,252 ms** sau khoảng trống. Đây là một khoảng trống ở phía gửi trong phiên chẩn đoán. LTTng bật rộng và worker gặp lỗi khởi tạo NumPy/Gazebo trong cùng phiên, nên dữ liệu không đủ để quy nguyên nhân về một hàm hoặc giải thích các failure lịch sử. [Trace thô](../evidence/b1b_command_bridge_isolation/original_bridge_ust/) · [Các timestamp đã căn chỉnh](../evidence/b1b_command_bridge_isolation/original_ust_timing.csv)

CTF dùng đồng hồ monotonic 1 GHz. Đối chiếu `rmw_take` của đúng handle và PID với bridge callback cùng tiến trình cho sai khác nhỏ nhất **8,9 µs** trong cửa sổ. PID, boot ID và thời gian mô phỏng được lưu riêng. Twist zero không chứa mã duy nhất nên phân tích dùng khoảng thời gian và số đếm, giữ giới hạn về ghép từng lệnh.

## Lỗi mới phát hiện và sửa theo bằng chứng

1. **FAIL strict preflight đầu tiên sau khi tách bridge.** Arm zero được chấp nhận và watchdog không hết hạn. Tuổi lease lớn nhất **142,351 ms**. Sau khi cặp feedback mới đầu tiên đã hợp lệ, tick 145–146 thấy scan cũ **302,44–329,71 ms** theo wall time. Odom tương ứng chỉ **72,91–60,22 ms**. Thời gian mô phỏng ở scan chỉ cũ **97–100 ms** khi thời gian thực đã vượt giới hạn. Supervisor báo `stale_feedback`, toàn bộ đầu ra vẫn zero. Tiêu chí yêu cầu feedback tươi suốt cửa sổ arm vì vậy trả FAIL. [Trace và validator](../evidence/b1b_command_bridge_isolation/strict_qualification/run_01/)
2. Tăng LiDAR trong fixture từ 10 lên **20 Hz theo sim time** để duy trì budget wall-time khi RTF thấp. Các world mặc định vẫn 10 Hz. Scan giữ 360 tia, cùng hình học và cấu hình phạm vi. Giữ timeout **300 ms**, chuẩn dừng **0,85 s** và giới hạn lệnh.
3. Worker không nạp được binding Gazebo biên dịch với NumPy 1.x khi dùng NumPy 2.5.4 từ venv. Đã chọn riêng NumPy 1.26.4 hệ thống qua một symlink chỉ chứa gói NumPy trong workspace kiểm chứng, ngoài repo. Python 3.12, Gymnasium 1.4.0, SB3 2.9.2 và môi trường hiện có được tái sử dụng. Smoke import binding `gz.transport13` trả 0. [Log import](../evidence/b1b_command_bridge_isolation/worker_import_numpy_abi.log)
4. Bài khởi động worker đã kiểm tra watchdog, owner, epoch và lệnh cuối zero trong cửa sổ không arm. Khi worker thoát, harness ghi lỗi ngay. Kết thúc hợp lệ dùng cùng stop tương quan và shutdown Gazebo trên update thread như preflight.

## Môi trường nạp checkpoint và binding Gazebo

Lượt không arm đầu tiên dừng với `ModuleNotFoundError: numpy._core.numeric` khi dùng NumPy 1.26.4 để đọc checkpoint SAC đã ghi bằng NumPy 2. Thử shim offline tiếp tục gặp khác biệt serialize bộ sinh ngẫu nhiên PCG64. Shim thử nghiệm không được áp dụng vào runtime. Watchdog hết hạn **301,119 ms** sau khi teardown supervisor đã bắt đầu khoảng **313,185 ms**. Không có arm trong phép thử đó. [Lỗi worker và teardown](../evidence/b1b_command_bridge_isolation/readiness_sac/)

Dùng lại NumPy 2.5.4 của venv gốc và khởi tạo binding `gz.transport13` trước SB3 trên entrypoint CLI của worker. Probe import theo đúng thứ tự xác minh binding Gazebo khởi tạo được và SB3 nạp được trong cùng tiến trình. Cảnh báo OpenCV hệ thống dùng ABI NumPy 1.x vẫn xuất hiện từ import tùy chọn của SB3. Giữ các kiểm tra SHA-256, contract policy, clock và epoch. [Probe import](../evidence/b1b_command_bridge_isolation/worker_numpy2_import_order.log)

Hồi quy cả repo dùng môi trường NumPy 2 của venv, vì pandas của bộ test lịch sử cần API NumPy 2. Môi trường NumPy 1 thử nghiệm có **207 PASS, 3 ERROR** do pandas. Bản hồi quy trước khi chỉnh thứ tự import có **210 PASS**, hai gói ROS build thành công, xacro 20/10 Hz đúng scope và `git diff --check` PASS. [Log NumPy 1](../evidence/b1b_command_bridge_isolation/regression/pytest.log) · [Log hồi quy NumPy 2](../evidence/b1b_command_bridge_isolation/regression_native_numpy/pytest.log)

Trong lượt LTTng, từ timer 509 vào đến publish 511 mất 367,327 ms wall và thread supervisor tích lũy 360,607 ms CPU. Logger ghi riêng bước lấy sample/TF 117,650 ms. Cửa sổ này có nhiều CPU thực thi, khác với khoảng trống bridge 315,653 ms ở lượt trước. Trace hiện có thiếu call stack của phần CPU còn lại.

## Preflight theo fingerprint cuối

- **PASS 10/10.** Mỗi fixture có domain và partition riêng. Tất cả lượt có ownership đúng, arm tường minh, ít nhất 1 giây quan sát zero, stop tương quan và teardown sạch. Tuổi lease lớn nhất **136,481 ms**. Tuổi trạng thái downstream lớn nhất tại arm **22,917 ms**. [Kết quả từng lượt](../evidence/b1b_command_bridge_isolation/strict_worker_runtime_summary.json)
- **PASS SAC và PPO không arm.** Hai worker nạp checkpoint gốc và mỗi worker gửi 17 candidate. SAC lease tối đa **137,543 ms**, PPO **118,258 ms**. Tất cả lệnh cuối và mục tiêu bánh xe là zero. Có yêu cầu stop tương quan trước teardown. [SAC](../evidence/b1b_command_bridge_isolation/worker_runtime_readiness_sac/strict_pass.json) · [PPO](../evidence/b1b_command_bridge_isolation/worker_runtime_readiness_ppo/strict_pass.json)

## Kiểm tra ranh giới yêu cầu dừng và DDS

Phiên arc và SAC trên cấu hình trên đã PASS. Phiên PPO kế tiếp **FAIL** ở assertion của harness về thứ tự lệnh sau dừng. Hồ sơ âm tính được giữ nguyên. Chuỗi dừng trước hai bài chèn lỗi đang chờ.

Trong phiên PPO, so với yêu cầu stop, watchdog nhận yêu cầu sau **1,384 ms**, supervisor phát hiện sau **6,150 ms** và ghi publish zero sau **10,179 ms**. Publish nonzero cuối ở nguồn kết thúc sau **4,640 ms** kể từ yêu cầu, trước khi supervisor phát hiện. Watchdog đã latch và không refresh lease lần nào sau receipt. Observer đọc một lệnh nonzero **0,380 ms** sau mốc publish zero ở source và trước khi observer nhận zero đầu tiên. Đây là hai ranh giới ở hai tiến trình với hàng đợi riêng. Bằng chứng xác định thứ tự các sự kiện, giới hạn ghép từng Twist vẫn áp dụng. [Dòng thời gian PPO FAIL](../evidence/b1b_command_bridge_isolation/ppo_failed_observer_timeline.json) · [Log gốc](../evidence/b1b_command_bridge_isolation/worker_runtime_motion/ppo/)

Sửa harness và validator để kiểm tra đồng thời: nguồn phát thật không xuất nonzero sau khi phát hiện stop, nguồn có publish zero, observer chuyển sang zero trong ngưỡng và không còn đọc nonzero sau mốc chuyển, downstream không refresh lease sau latch và bánh xe tiếp tục có mục tiêu zero. Vẫn cần pose Gazebo và odometry đạt tiêu chí dừng 0,85 s. Kiểm thử hồi quy giữ cả trường hợp message đã phát còn trong hàng đợi và các trường hợp phải reject gồm nguồn thật phát nonzero muộn, observer đọc nonzero sau khi đã đọc zero, hoặc thiếu bằng chứng publish zero tại nguồn.

## Expiry tại timer đầu và cách ly khởi tạo logging

Lượt zero-only thứ hai sau khi sửa harness có watchdog age **302,002 ms**, ngay trước timer 2. Watchdog chỉ refresh một lần. Khoảng timer 1 đến timer 2 **314,945 ms** và trong khoảng lease không có publish thứ hai. Publish 1 kết thúc sau **0,452 ms**, callback bridge kết thúc sau **0,364 ms**, rồi watchdog nhận và refresh. Supervisor từ chối arm vì downstream `expired`, bánh xe giữ zero. [Lượt FAIL](../evidence/b1b_command_bridge_isolation/strict_qualification_stop_boundary/run_02/)

Đường `_tick()` ghi trace timer end trước khi gọi logger đồng bộ lần đầu. Logger INFO cho lý do đầu tiên xuất hiện gần timer 2. Mã rclpy Jazzy lấy thông tin frame, resolve đường dẫn và gọi handler native đồng bộ. Thời gian riêng từng thao tác trong lượt lỗi chưa có trace. Khởi tạo logger trước khi tạo publisher và timer để đưa chi phí lần đầu ra ngoài cửa sổ lease. Khi nhận yêu cầu stop tương quan, supervisor xóa candidate, áp dụng latch và gọi publish zero trước khi ghi hai bản tin log. Các mốc detection và publication được chụp trước logging.

**Kết quả cuối: PASS** cho 10 strict preflight, hai lượt khởi động worker không arm và năm bài chuyển động hoặc fault recovery. Logger khởi tạo mất 25,476–52,148 ms và luôn hoàn tất trước publish đầu. Xem [báo cáo đóng B1b](b1b_completion_review.md#kết-quả-mới-nhất-và-quyết-định-đóng-b1b).


## Audit offline bổ sung: khoảng trống callback 315,653 ms

Phân tích lại trực tiếp binary `bridge-79998.bin` của lượt `with_recovery/timeout` (SHA-256 `f7185952837f2ef36cccc2c06d9a50001d3ac2cdb691cb2b4e596d7936fbd0f0`) làm rõ ranh giới callback trước đó:

- Callback sequence 1983 bắt đầu; Gazebo `Publish()` trả `true` tại +0,246576 ms; callback kết thúc tại +0,255352 ms.
- Callback sequence 1989 tiếp theo bắt đầu tại +315,653171 ms tính từ entry trước. Khoảng callback-exit → entry tiếp theo là 315,397819 ms.
- Trong khoảng giữa hai entry có 6 lần supervisor `publish()` trả về; mỗi lần tối đa 0,370584 ms. Các message cuối đều zero. Gazebo `/clock` tiếp tục có 174 mẫu.
- Tất cả sự kiện callback và supervisor trong đối chiếu dùng `CLOCK_MONOTONIC` cùng boot ID `ea28c212-0d30-44cc-b9fd-3ed571f00fdf`. Không có arm transition; đây là audit offline, không phát lệnh.

Điều này loại trừ giả thuyết rằng callback 1983 còn mắc bên trong chuyển đổi hoặc Gazebo publish trong toàn bộ gap. Nó **không** phân biệt được message DDS chưa tới DataReader, wait-set/executor chưa dispatch, RMW take bị trì hoãn hay message bị mất: binary không ghi availability, `rmw_wait` hoặc `rmw_take`. `Publish() == true` không được coi là bằng chứng cho một watchdog refresh cụ thể; Twist zero không có ID để ghép từng message. Chi tiết máy đọc được nằm trong [callback_gap_offline_audit.json](../evidence/b1b_fault_closure/with_recovery/timeout/callback_gap_offline_audit.json).

**Quyết định:** nguyên nhân của watchdog hết hạn lịch sử 300,092 ms vẫn **UNRESOLVED**; B1b Gate 1 vẫn **BLOCKED**. Không sửa QoS/executor, không chạy preflight mới và không thực hiện chuyển động trong lượt audit này. Bước đo causal còn thiếu là ghi nhận message readiness/take ở đúng subscription bridge của đúng phiên, tách khỏi callback dispatch; bất kỳ hook readiness nào phải được kiểm tra overhead trước khi dùng trong zero-only chẩn đoán.

## Đối chiếu bổ sung LTTng: một lần hết lease do khoảng xử lý trước publish

Audit offline riêng của `ai/evidence/b1b_command_bridge_isolation/original_bridge_ust/` cho thấy một cơ chế xác định được trong **lượt khác**:

- Trace ánh xạ subscription `/cmd_vel` của bridge PID 81361 tới RMW handle `0x5D8F76ED9970`. Ở cuối cửa sổ trước lỗi có `rmw_take=True` tại 98011.676356481; callback bridge đi qua các event 3057–3062 và `gz_pub.Publish()` trả true. Watchdog ghi nhận command tại 98011.685608113, refresh lease tại 98011.685747763. Các mốc này cho thấy đường lệnh hoạt động trước khoảng trống; không ghép định danh từng Twist zero.
- Lần refresh cuối trước expiry là sequence 1021; event watchdog expiry sequence 1022 xảy ra tại 98011.986254622, tức **300,506859 ms** sau refresh. Mẫu status đầu tiên hiển thị `expired` lúc 98012.002625 và xác nhận wheel targets vẫn zero.
- Supervisor timer sequence 509 bắt đầu tại 98011.701928411. Trace publish-call sequence 511 chỉ xuất hiện tại 98012.069255038: khoảng **367,326627 ms** sau timer start và **83,000416 ms sau event expiry**. Thread CPU tăng **360,607321 ms** trong khoảng đó. Lần publish thực tế mất khoảng 0,252 ms.
- `supervisor.log` ghi `snapshot_ms=377.627` tại monotonic wall 98012.065184633. Đây là metric mà phiên runtime gán cho khoảng lấy snapshot trước quyết định/publish. Trace thành phần khác ghi sample/TF là 117,650 ms; metric đó có ranh giới hẹp hơn và không giải thích toàn bộ khoảng. Source snapshot của phiên cũ không được lưu nguyên vẹn, nên không quy 377,627 ms cho một sub-call cụ thể.

Thread CPU gần bằng wall time, vì vậy chờ scheduler không phải lời giải thích chính cho **lượt này**. Bằng chứng quy được expiry này cho khoảng xử lý trước publish kéo dài; phần code/hook nào tiêu tốn CPU còn chưa xác định, và overhead LTTng cũng chưa được đo. `run_config.json` ghi SHA source cũ khác SHA file hiện tại; vì vậy chưa thể nói current source đã khắc phục cơ chế này. Run config ghi algorithm SAC nhưng worker log rỗng, 2.142 supervisor publish-call đều zero và watchdog giữ bánh xe zero: đây không phải SAC motion.

Kết quả này là một failure riêng trong LTTng diagnostic run; **không** giải thích hồi tố expiry lịch sử 304,510 ms hay khoảng trống callback của lượt 300,092 ms. Chi tiết/tính toán và SHA đầu vào nằm trong [snapshot_expiry_offline_audit.json](../evidence/b1b_command_bridge_isolation/original_bridge_ust/snapshot_expiry_offline_audit.json). Audit không sửa code, không chạy simulation mới, không đổi ngưỡng; Gate 1 vẫn **BLOCKED**.
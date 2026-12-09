# B1b — khôi phục probe E-stop và chặn candidate trước acknowledgement

Ngày 2026-12-08. Branch `feat/gazebo-policy-adapter`, HEAD `8d421dd0944b6ee0d47b216ff4b2f2617ccaa158`. Working tree giữ nguyên các thay đổi trước đó; không commit/push/merge.

## Kết luận hiện tại

Đã tái hiện cơ chế lỗi request Python Gazebo khi có subscription đồng thời, sửa đường probe bằng native C++ process riêng, và xác minh tích hợp zero-only. Cũng đã tái hiện và sửa việc candidate được tạo trước lease acknowledgement nhưng giao đến sau acknowledgement vẫn có thể đi qua supervisor. Chưa dùng kết quả zero-only để tuyên bố B1b motion hoàn tất.

Lỗi lịch sử `policy_checked_10` 304.510 ms, publish 318.592 ms và rclpy RuntimeError vẫn UNRESOLVED. Lần E-stop probe thất bại ngày 07/12 không lưu tuple hoặc service handler boundaries, vì vậy không thể khẳng định nguyên nhân chính xác của chính lần lịch sử đó từ fixture mới.

## Bằng chứng transport

Fixture độc lập không có robot, chạy partition riêng, responder C++ với Boolean response true/false, handler failure và missing provider. Installed gz-transport13 13.6.0, gz-msgs10 10.4.0, Python 3.12.3, ROS Jazzy. Mọi đối chiếu thời gian của fixture dùng CLOCK_MONOTONIC và boot `52dd9e54-ea03-480f-b64d-38c797ce6fe3`; không trừ thời gian với các log boot cũ.

- Native client phân biệt được request completion, handler success và Boolean response.
- Python không subscription nhận được cả true/false response hợp lệ trong khoảng 202–205 ms. False response có serialized bytes rỗng là protobuf hợp lệ.
- Khi client Python đồng thời nhận tick subscription, request false và true đều timeout 1500.802/1500.604 ms dù server handler đã chạy. Heartbeat gap 1504.549/1505.326 ms; CPU thread chỉ khoảng 0.55/0.33 ms. Chỉ low CPU không đủ chỉ ra nguyên nhân; ở đây còn có đối chứng subscription/no-subscription và source upstream.
- Python trả result=true ngay cả khi server handler trả failure; không được dùng boolean Python đó như bằng chứng handler success.
- Upstream sửa đúng cơ chế giữ GIL trong RequestRaw, khiến transport reception thread không lấy được GIL cho subscription callback và không xử lý service response: [commit b5ce18e](https://github.com/gazebosim/gz-transport/commit/b5ce18eec56dab1bc6ebb3c450d5973ff7baa4b3). Đây là nguồn đối chiếu; fixture chạy thư viện thực tế đã cài. Không patch hoặc nâng cấp ROS/Gazebo đã cài.

Raw: `../evidence/estop_probe_diagnosis_20261208_01/fixture_run_02/`, bao gồm server timestamps, client heartbeat/ticks và stdout/stderr từng case. Code tái lập nằm ở `fixture/`. Fixture đầu tiên không chạy case nào vì build trong /tmp không còn tồn tại; lỗi giữ ở `fixture_attempt_01_error.txt`. Nguyên nhân mất thư mục tạm chưa được chứng minh. Đã chuyển build sang audit_sandbox và giữ phiên WSL có lifetime giới hạn.

## Sửa đổi

- `src/robot_aplus_simulation/src/watchdog_readiness_probe.cpp`: một read-only Boolean=false request, không publisher, không arm, không retry. Ghi riêng executed/service_success/response_data, PID/TID, boot ID và thời gian start/request/completion. Không tăng timeout 1500 ms hiện có.
- `ai/src/robot_aplus_rl/watchdog_readiness_probe.py`: chạy helper trong process riêng, giữ executor/heartbeat của caller hoạt động, lưu raw output trực tiếp, từ chối thiếu log, sai boot/PID/service/clock, timeout, lỗi handler hoặc trạng thái latch.
- Verifier và readiness của independent abort guard dùng helper. Đường abort true vốn chạy process riêng được giữ; callback E-stop thêm hai trace entry/return bằng writer có sẵn.
- Supervisor ghi mốc acknowledgement và chỉ nhận candidate có source creation timestamp lớn hơn mốc đó. Candidate bị chậm qua boundary không được replay.

Fixture helper mới từ chối đúng latched, handler failure và missing provider. Callback parent vẫn hoạt động trong khi child chờ; heartbeat gap lớn nhất 5.688 ms. Đây là phép so sánh responsiveness trên fixture, không phải benchmark overhead của toàn stack.

## Regression và tích hợp

| Kiểm tra | Kết quả |
|---|---|
| Regression trước candidate boundary fix | 368 PASS |
| Regression tái hiện candidate cũ đến sau ack | 2 FAIL có chủ đích, raw `candidate_boundary_before.log`; mock output 0.006 m/s |
| Toàn bộ test sau sửa candidate boundary | 370 PASS, exit 0 |
| Hai ROS packages | Build PASS, exit 0 |
| py_compile / git diff --check | PASS, exit 0 |
| Zero-only pre-arm sau native probe | PASS: 110 final zero, 86 receive/refresh, max lease age 146.135 ms |
| Independent abort guard zero-only | PASS: 126 final zero, pre-E-stop max lease age 148.638 ms; guard thấy trigger và downstream latch |
| Zero-only sau candidate boundary fix | PASS: 119 final zero, max lease age 148.147 ms |
| PPO/SAC motion với code mới | NOT RUN |
| Moving-stop với code mới | NOT RUN |

Các lệnh và exit code chính xác ở `*_result.json`, `*_command.json`, `*_exit.json`; stdout/stderr build/test ở cùng evidence directory. Test đầu tiên dùng venv không đúng cấu hình plugin exit 3 vì ROS launch plugin thiếu lark trên sys.path; giữ `pytest.log`. Lệnh đúng tái sử dụng interpreter system + site-packages venv hiện có và PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 như các lệnh repo trước đó; không cài package. Hai lần helper test lỗi import do launch environment chưa đủ cũng được giữ, không tính như test PASS.

Cả ba phiên Gazebo không dịch chuyển ground truth, không nonzero final command, không watchdog_expired. Trace writer completed, dropped=0. Phiên đầu có hai watchdog status age 328.085/308.798 ms ở startup trước supervisor creation; không dùng để arm. Phiên abort guard có command_age 437.522 ms tại correlated stop nhận sau E-stop đã latch; đó là age sau explicit stop, không phải active lease violation.

## Giới hạn handshake và gate

Các kiểm chứng mới chứng minh native readiness, explicit arm/lease acknowledgement và zero-only stop path. Mock regression chứng minh candidate cũ không đi qua boundary. Watchdog hiện chỉ nhận một arm thành công mỗi instance (`!armed_`), reset/recovery dùng epoch mới và respawn; chưa tuyên bố hỗ trợ nhiều arm generation tùy ý trong cùng instance. Motion budget downstream vẫn bắt đầu tại OnArm và không được kéo dài bằng status ack. Không nới watchdog 300 ms hoặc stop acceptance 0.85 s.

B1b policy motion gate chưa đóng nghiệm thu: cần qualification reliability và moving-stop/current policy path theo safety gate. Không coi ba test zero-only khác mục tiêu là chuỗi 10/10 qualification. Stage C benchmark và motion không được suy ra hoàn tất từ các kết quả này.

Đã gửi cập nhật vào cuộc chat Chrome đúng URL người dùng chỉ định. Review ChatGPT được lưu cùng evidence; bảng Boolean trong phản hồi đầu đã đảo semantics và đã được phản biện theo source thực tế. Tư vấn bên ngoài không được dùng thay cho test hoặc authorization.


## Qualification sau sửa — 10 phiên độc lập

**PASS 10/10** trên đúng source manifest đã freeze. Tổng 1.080 final commands, tất cả zero; không watchdog expiration hoặc ground-truth displacement. Max lease age 156.532 ms; max status source age 85.800 ms. GID owner khớp process supervisor, publication call/return đầy đủ, writer dropped=0, lease acknowledgement có creation boundary và correlated stop hiện diện trong cả 10 trace. Mỗi phiên có output/partition/process riêng; không tự retry và batch sẽ dừng ở lỗi đầu tiên. Raw và command từng phiên: `../evidence/estop_probe_diagnosis_20261208_01/strict_zero_qualification/summary.json`; kiểm tra trace độc lập: `independent_trace_audit.json`.

Kết quả này hoàn tất zero-only qualification cho mã hiện tại. Moving-stop và policy motion trên bản sửa cuối vẫn NOT RUN; không tuyên bố B1b hoàn thành hoặc giải quyết nguyên nhân các lỗi timing lịch sử.


## Cập nhật motion qualification 08/12/2026

Forward synthetic stop và hai cung kết hợp ±0,04 rad/s đều PASS trong phiên Gazebo riêng: từng lượt có chuyển động ground-truth trước stop, mọi final command sau deadline bằng zero, stop odometry/Gazebo dưới 0,85 s và không watchdog expiration. SAC bounded 0,5 s sau đó **FAIL vì không có chuyển động trước stop**. Nguyên nhân trực tiếp theo timeline là cửa sổ 500 ms bắt đầu trước yêu cầu Gazebo arm, trong khi giao dịch CLI arm mất 642,668 ms và fresh lease ACK tới sau deadline; candidate trước ACK bị loại đúng quy tắc và không có nonzero final command. 10 phiên zero-only trước đó có arm CLI 363,494–647,565 ms, median469,725 ms. Đây chưa xác định phần con bên trong độ trễ CLI. Worker tạo94 candidates (63 nonzero), nhưng mọi569 final commands zero, pose không đổi, watchdog E-stop/zero targets và không expiry. Không có lần policy-motion retry. Xem [`sac_bounded_window_analysis_2026-12-08.md`](sac_bounded_window_analysis_2026-12-08.md) và raw `../evidence/estop_probe_diagnosis_20261208_01/`. Lỗi lịch sử304,510 ms/318,592 ms/rclpy vẫn UNRESOLVED.

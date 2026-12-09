# B1b — đo và kiểm định independent abort

## Kết quả hiện tại

Đã sửa lỗi harness chốt snapshot trước khi E-stop bất đồng bộ được quan sát. Client độc lập nay chuẩn bị Gazebo Transport trước authorization, xác nhận read-only response, sau đó nhận một deadline `CLOCK_MONOTONIC` có boot ID. Client chỉ gửi một yêu cầu E-stop, không arm, không tạo publisher và không retry. Thiếu/sai/hết hạn schedule sau ready dẫn tới E-stop và exit failure. Chưa coi kết quả này là hoàn tất điều hướng hay benchmark Stage C.

Các bằng chứng nằm trong `ai/evidence/b1b_fault_closure_current_20261208/abort_path_diagnosis/`. Mọi phép đo trong hồ sơ này cùng boot `52dd9e54-ea03-480f-b64d-38c797ce6fe3`; thời gian mô phỏng được lưu riêng. Ngưỡng watchdog **300 ms**, stop **0,85 s**, dwell **0,20 s simulation time** không đổi. Giới hạn chuyển động **0,02 m/s** và **0,04 rad/s** không đổi.

## Nguyên nhân đã xác định và giới hạn

Lượt `timeout_03` vẫn **FAIL**. Vòng chờ wall-time cố định kết thúc trước khi danh sách pose có mẫu `emergency_stop`, làm `min()` nhận tập rỗng. Đây là lỗi thứ tự thu thập bằng chứng. Offline replay chỉ chứng minh nhánh stale-command đã dừng trong 0,366 s; không chứng minh fallback của chính lượt đó. Không sửa log hoặc nhãn FAIL cũ.

Độ trễ 918,939 ms từ mốc abort dự kiến đến callback plugin của lượt cũ chưa phân tách được do thiếu timestamp phía client. Fixture mới đo request false khi robot đứng yên:

| Client mới | Từ gọi client tới plugin entry | Handler plugin | Từ plugin return tới client return | Tổng |
|---|---:|---:|---:|---:|
| `gz service` CLI | 302,478 ms | 0,052 ms | 101,589 ms | 404,120 ms |
| Python native, process không subscription | 102,557 ms | 0,057 ms | 101,106 ms | 203,720 ms |

Raw: `zero_probe_01/stop_probe_{cli,native}.jsonl`, `watchdog.jsonl`; đối chiếu: `readonly_latency_alignment.json`. CLI timestamp bọc việc khởi chạy process, chưa phải timestamp gửi byte transport. Các request false dùng cửa sổ tuần tự riêng, mỗi cửa sổ có đúng một callback; không phát minh ID chung trong message Boolean hoặc Twist. Các số này hỗ trợ chuẩn bị client trước deadline, **không chứng minh nguyên nhân đầy đủ của delay cũ**.

## Kiểm định trên phiên bản hiện tại

| Run | Kết quả | Dừng Gazebo / odometry | Bằng chứng bổ sung |
|---|---|---:|---|
| `zero_probe_01` | PASS, toàn zero | Không có chuyển động | Owner/epoch/arm/stop; max lease age 142,324 ms |
| `zero_scheduled_abort_01` | PASS, toàn zero | Không phải moving-stop | Native request 2,233 ms; deadline tới pose E-stop 14,133 ms; quan sát đủ dwell |
| `moving_stop_01` | PASS | 16,161 / 18,940 ms | Cung kết hợp có chuyển động; active 0,789108 s; max lease age 125,838 ms |
| `timeout_04`, SAC SIGSTOP | PASS probe và audit trace | 138,507 / 204,346 ms | Supervisor `stale_command`; fallback sau fault 565,888 ms; max lease age 131,256 ms |
| `sensor_loss_01`, PPO SIGSTOP bridge LiDAR | PASS probe và audit trace | 248,539 / 329,282 ms | Supervisor `stale_feedback`; fallback sau fault 572,194 ms; max lease age 116,794 ms |

SAC và PPO đều có nonzero candidate, nonzero final command và displacement đo được trước fault. Goal distance lần lượt 0,800000 → 0,799519 m và 0,800000 → 0,799040 m. **Không đạt goal**; không suy ra navigation success từ chuyển động này. Sau fault, supervisor dừng trước fallback. Process bị suspend chỉ được resume sau khi E-stop đã latch; dữ liệu/candidate phục hồi không gây tự arm hay chuyển động trở lại. SAC recovery dwell: Gazebo 0,226 s, odometry 0,200 s, drift/velocity bằng zero. PPO chi tiết trong `fault_recovery_window.json` của run tương ứng.

Hồ sơ lưu client request call/return, plugin entry/return, epoch, source fingerprint, checkpoint hash, ROS final commands, clock, odometry, pose và lifecycle. E-stop Boolean không mang event ID: ID trong client chỉ là local correlation ID; callback plugin được liên hệ bằng cửa sổ service tuần tự, cùng boot/PID đã xác minh. Không ghép message Twist theo payload.

## Lỗi công cụ kiểm tra được bảo toàn

File cũ `validate_fault_dwell_fix.py` chứa mã sinh validator thay vì validator. Khi được gọi sau `timeout_04`, nó từ chối ghi đè chính nó, exit 1. Probe Gazebo đã exit 0 và có đủ raw evidence. Lần lỗi validator được giữ ở `timeout_04/validator.log` và `validator_attempt_01.result.json`. Validator mới `validate_scheduled_fault.py` kiểm tra lại chính trace đó, không chạy lại chuyển động: exit 0, stdout và command ở `validator_attempt_02.*`. Không gọi wrapper ban đầu là PASS và không xóa lỗi công cụ.

File report cũ cũng chứa mã writer; đã lưu nguyên byte/hash ở `previous_report_bytes.txt` và `report_repair.json`, rồi khôi phục đúng phần báo cáo có sẵn trong completion review. Việc sửa report không thay đổi nhãn hay dữ liệu thí nghiệm.

## Regression

**412 pytest PASS**, một warning Matplotlib Axes3D không liên quan tới đường điều khiển; hai ROS packages build PASS; `py_compile` và `git diff --check` PASS. Không cài mới dependency. Interpreter `/usr/bin/python3` tái sử dụng site-packages venv hiện có, cùng ROS/vendor paths. Lệnh, exit code và stdout/stderr nằm trong `regression/*result.json`, `pytest.xml` và `colcon_log/`.

## Gate và rủi ro

Chuỗi đầu `zero_qualification/` kết thúc **7 PASS / 1 FAIL / 2 NOT RUN**. Runner tự tính domain 226..235; phiên 8 dùng domain **233** và Fast DDS từ chối vì port vượt giới hạn. Lỗi xảy ra ngay lúc ROS initialization, trước supervisor publisher, robot spawn và arm; batch dừng. Log lỗi thật và `failure_classification.json` được giữ. Đây là lỗi runner đã xác định, không phải watchdog expiration.

Runner sửa dùng domain **84..93**, kiểm tra dải 0..101 trước launch. Chuỗi mới được lưu tại `zero_qualification_domain_checked/`, chạy lại từ đầu với partition và output riêng. Không cộng dồn 7 PASS cũ hoặc gọi run 08 cũ là PASS. Chỉ dùng outcomes đã hoàn tất để quyết định.

Lỗi lịch sử watchdog **304,510 ms**, publish **318,592 ms**, và subscription RuntimeError vẫn **UNRESOLVED**; không quy nguyên nhân của từng log lịch sử cho fixture mới. Lỗi snapshot đã được chứng minh; đường abort cũ khởi chạy CLI sau deadline và chi phí client/discovery được đo riêng trong fixture mới. Chưa xác định thành phần gây toàn bộ khoảng trễ 918,939 ms của lượt cũ. Không tăng timeout/stop threshold, không thay QoS hoặc executor.

Goal completion, benchmark Stage C và collision-contact assessment là **NOT RUN trong chu kỳ này**. Gate B1b chỉ có thể đóng trong phạm vi smoke/fault đã kiểm định; các kết quả này không đủ để nghiệm thu điều hướng tới đích hoặc toàn Stage C.

## Kết quả qualification đã hoàn tất

**PASS 10/10** tại zero_qualification_domain_checked/, source fingerprint harness 39fef3bf0112b4a2967c17e16de688af3772f0f724d160d1d644f923a553e65f. Tất cả phiên domain 84..93, partition/GID/process riêng, một explicit arm, current epoch, fresh watchdog status và zero-only. Tổng 1.149 final zero commands. Max lease age 165,674 ms; max deadline-to-pose-E-stop 33,636 ms. Không watchdog expiration, simulator stall hoặc nonzero wheel target. Trace writer hoàn tất, không drop; process cleanup không SIGKILL. Audit raw độc lập exit 0: current_evidence_audit.json, script finalize_current_audit.py --qualification zero_qualification_domain_checked.

Cổng kỹ thuật cho bounded fixture smoke/fault và recovery hiện PASS. Không coi 7 lượt prefix từ batch lỗi domain là thành viên chuỗi này. Những lần FAIL cũ giữ nguyên. Các thử nghiệm chưa thực hiện trên cấu hình navigation đầy đủ và Stage C benchmark vẫn NOT RUN trong chu kỳ này. Không tạo commit/push/merge; trạng thái Git chính xác được lưu cùng hồ sơ này.

Git tại thời điểm chốt: branch `feat/gazebo-policy-adapter`, HEAD `8d421dd0944b6ee0d47b216ff4b2f2617ccaa158`, main vẫn `063012aa6fc618045ee6b0875ef1aaf56db14306`. **19 tracked unstaged, 212 untracked entries theo porcelain mặc định, 0 staged**; 17.474 untracked files khi liệt kê đầy đủ. Tracked diff: 19 files, 2.841 insertions, 192 deletions, bao gồm toàn bộ dirty work có trước. Danh sách đầy đủ: `git_status.txt`, số liệu `git_status_summary.json`; patch tracked và snapshot source hiện hành được giữ tại cùng evidence directory. File core và evidence trước đó được giữ nguyên.

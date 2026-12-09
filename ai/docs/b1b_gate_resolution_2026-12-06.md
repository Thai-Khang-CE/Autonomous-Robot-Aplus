# Quyết định Gate 1 của Robot Aplus B1b

**BLOCKED.** Cơ chế hết lease trong `prearm_cooperative_server_stop/run_06` đã được khoanh vùng theo timeline. Căn nguyên native của khoảng chờ và nguyên nhân riêng của lần hết lease lịch sử 304,510 ms còn **UNRESOLVED**.

## Kết quả và giới hạn

| Trạng thái | Phép kiểm tra | Bằng chứng |
| --- | --- | --- |
| PASS | Hồi quy runtime đã có trong phiên trước | 210 pytest, hai package ROS, compileall và diff check. Xem `../evidence/b1b_motion_gate_2026-12-06/final_regression_02/`. |
| PASS | SAC và PPO giới hạn 0,8 s trong Gazebo | Cả hai có lệnh cuối khác zero, dịch chuyển và dừng. SAC 0,004201 s theo pose Gazebo và 0,027689 s theo odometry. PPO 0,020010 s và 0,032099 s. Cả hai dưới 0,85 s. Khoảng cách tới đích giảm, cả hai chưa tới đích. |
| PASS | SAC mất worker và PPO mất sensor | Dừng lần lượt 0,273789/0,278490 s và 0,112139/0,127917 s theo Gazebo/odometry. Raw ở `sac_worker_timeout_01/run/` và `ppo_sensor_loss_01/run/` trong thư mục bằng chứng motion gate. |
| FAIL | `prearm_cooperative_server_stop/run_06` | Watchdog hết lease ở 301,136 ms, trong lần gọi publish 307,054 ms. |
| FAIL | `trace_queue_zero_qualification/run_08` | Watchdog hết lease ở 300,924 ms trong khoảng gọi publish 294,369 ms. Trace logger đã được sửa trước phiên này. |
| FAIL | `policy_checked_10` lịch sử | Watchdog hết lease ở 304,510 ms. Thiếu trace publish/bridge của phiên để quy nguyên nhân. |
| NOT RUN | Xác nhận bản sửa căn nguyên và qualification 10 phiên theo bản sửa | Chưa có bản sửa căn nguyên native để đánh giá. Kết quả 10/10 trước đây ở `actual_disarmed_native/strict_10_run_audit.json` vẫn có giá trị trong cấu hình và thời điểm chạy đó. |
| NOT RUN | Điều hướng tới đích dài hơn, contact/collision trong loạt chuyển động ngắn, benchmark Stage C | Chờ đóng Gate 1 và phê duyệt phạm vi tương ứng. |

Candidate starvation tại ranh giới phục hồi đã được sửa và có bằng chứng từ test và các phiên chuyển động ngắn. Lỗi `rclpy` khi SIGINT chen vào native take trên `/tf` đã được tái hiện và xử lý bằng shutdown hợp tác. Hai sửa lỗi này có bằng chứng riêng với sự cố timing.

## Chuỗi sự kiện khi hết lease

Trong `run_06`, PID/TID 37297, cùng boot WSL và `CLOCK_MONOTONIC`:

| Mốc | Thời gian monotonic (s) |
| --- | ---: |
| Callback bridge trước khoảng trống | 74324,668436241 |
| Bắt đầu supervisor publish số 54 | 74324,716882760 |
| Watchdog hết lease ở tuổi lệnh 301,136 ms | 74324,970258849 |
| Callback bridge kế tiếp | 74325,023208269 |
| Supervisor publish số 54 trả về | 74325,023936945 |

Thread CPU trong lời gọi là 0,495 ms. Hai mẫu đúng TID trong khoảng đó ghi `futex_do_wait` và schedstat không đổi. Đây là bằng chứng thread chờ trong đường gọi publish trong lúc luồng lệnh qua bridge bị gián đoạn và watchdog hết lease. Các mốc này không ghép từng Twist theo payload. Chưa xác định khóa, thư viện hoặc bên giữ khóa.

Ở `supervisor_publish_futex_capture/run_01`, 30 mẫu khớp đúng cửa sổ publish số 37, cùng địa chỉ futex và op `0x80` (`FUTEX_WAIT_PRIVATE`). Lần gọi là 305,029631 ms wall và 0,416614 ms CPU. Lần receive ghi được đầu tiên sau khi call bắt đầu ở +312,506840 ms, sau khi call trả về, trong giai đoạn supervisor vẫn ghi `downstream_stop`. Watchdog trace của phiên ghi 127 refresh và không ghi một expiration. Lần này cho thấy khoảng chờ trong startup, không phải lần hết lease có cùng nguyên nhân đã được chứng minh. Xem `timing_correlation_run_01.json`.

## Kiểm tra lại bộ quan sát

Thư mục `../evidence/supervisor_publish_futex_capture/validated_observer_01/` giữ các lần thử dưới đây. Observer lấy dấu vào/ra trực tiếp qua mmap trong fixture zero-only và lấy mẫu syscall/schedstat. Bộ dò chỉ yêu cầu stack nếu còn ở trong publish ≥50 ms. Ptrace có thể làm đổi timing khi thực sự bắt stack, vì vậy phiên có bắt stack là bằng chứng chẩn đoán.

| Phép kiểm tra | Kết quả |
| --- | --- |
| Smoke với tiến trình ngủ có chủ đích | PASS. PID observer được xác minh theo UID, boot, start ticks. Observer đọc syscall và `eu-stack` ở tiến trình con trả exit 0, thấy `clock_nanosleep`. Không đổi Yama. Hai lần chạy smoke đầu lỗi import do dùng sai đường dẫn/venv, giữ log. |
| Khởi chạy lần đầu | FAIL thiết lập. Harness từ chối tên partition sai và chưa khởi động ROS/Gazebo. Lần chuẩn bị kế tiếp dừng vì lệnh tạo runner làm mất biến đường dẫn output. Cả hai không được tính là phiên preflight. |
| Preflight disarmed `run_03` | PASS trong phạm vi zero-only. 416/416 cặp publish, toàn zero, không arm. 96 refresh, gap tối đa 133,023 ms, publish tối đa 4,964 ms. Không expiry. |
| Cửa sổ chẩn đoán `extended` | PASS trong phạm vi zero-only. Cửa sổ 35,009 s, 1.117/1.117 cặp publish, 733 zero từ ROS observer, không arm. 796 nhận và 796 refresh, gap tối đa 127,709 ms. Publish tối đa 10,961 ms. Không expiry, zero wheel targets được kiểm tra trong cửa sổ. |
| Native stack của hiện tượng lỗi thật | NOT CAPTURED. Không có publish pending qua 50 ms trong hai phiên mới. |

Hai phiên mới dùng boot và clock so sánh được, trace supervisor hoàn tất, dropped=0. Observer thu 957 và 4.334 mẫu với thời gian lấy mẫu p95 1,858 ms và 2,358 ms. Các số này là chi phí vòng lấy mẫu, chưa phải đo ảnh hưởng CPU lên middleware. Không có so sánh có/không observer cùng điều kiện để quy overhead chính xác.

Các lỗi đọc `/proc/thread/syscall` ghi ở run 02/03 cũ xuất hiện lần lượt 261,689 ms và 190,492 ms sau marker supervisor shutdown. Run 03 và extended mới cũng gặp một lỗi lúc teardown, sau marker 295,258 ms và 245,475 ms. Các lỗi đó không giải thích việc thiếu stack trong cửa sổ đang chạy. Smoke đã kiểm chứng quyền của cả observer và stack helper. Review độc lập trong ChatGPT cũng phân biệt được cơ chế vận hành của run 06 với căn nguyên native còn thiếu.

## Quyết định

Sửa lỗi ở runtime chỉ khi có bằng chứng xác định điểm chờ hoặc một cơ chế tái hiện có thể kiểm tra trước/sau. Phiên zero-only khỏe giúp xác minh phép đo. Gate 1 còn đóng vì chưa giải thích và khắc phục được lần publish bị chặn có thể khiến watchdog hết lease. Watchdog 300 ms và tiêu chí stop 0,85 s được áp dụng như trước. Không có sửa đổi production mới trong phiên observer, và không tính kết quả hồi quy trước đó là lượt chạy lại. Các script diagnostic mới đã qua `py_compile` và `bash -n` trước khi chạy.

## Chẩn đoán tại lời gọi mutex

[Probe native](native_publish_wait_diagnosis.md) đã nhận diện đúng khóa thử và quan sát hai cửa sổ zero-only của supervisor thật. Lần chờ lịch sử chưa tái hiện. Gate 1 vẫn BLOCKED.


## Kết quả sau khắc phục Fast DDS và teardown

Kết quả mới nhất thay quyết định Gate 1 trước đó: 10/10 strict preflight zero-only PASS với supervisor Fast DDS qua loopback UDPv4 và đóng fixture từ vòng update. Tất cả kết quả FAIL lịch sử giữ nguyên. Motion với cấu hình mới chưa chạy. Xem [bản sửa và bằng chứng](fastdds_loopback_remediation.md).

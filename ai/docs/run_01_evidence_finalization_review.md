# Review finalization của Run_01 bằng dữ liệu hiện có

## Kết luận

Run_01 tiếp tục BLOCKED vì chưa có bằng chứng watchdog trace finalization hoặc exit status Gazebo. Review chỉ đọc source và raw logs, không chạy ROS/Gazebo mới, không chạy lại qualification. Các bản sao log gốc được bổ sung vào ai/evidence/prearm_qualification/original_logs cùng SHA-256. Không sửa dữ liệu gốc.

## Bằng chứng tìm thêm

Đã kiểm tra ROS log gốc /home/nvviet05/.ros/log/2026-12-05-14-32-15-080912-LAP-17-464/launch.log và file supervisor python3_661_1796481140224.log. ROS launch log gốc ghi PID Gazebo 515, bridge 517/519, supervisor tương ứng evidence PID 661. Nó ghi SIGINT và bridge/state-publisher thoát sạch. Không có Gazebo process finished cleanly, exit status hoặc watchdog_trace_summary.

Gazebo log gốc /home/nvviet05/.gz/sim/log/2026-12-05T14:32:15.477987959/server_console.log ghi signal[2] lúc 14:32:33.5618 và SensorsPrivate::Stop lúc 14:32:33.5623. Không có ghi nhận hoàn tất shutdown sau đó. Dấu SensorsPrivate::Stop cho biết đường stop đã bắt đầu; không đủ căn cứ kết luận renderer bị hang. std::cerr của plugin không phải mọi dòng đều được Gazebo Console logger ghi, nên không suy từ file này rằng summary chưa từng phát. Không tìm được summary hoàn tất trong các artifact gốc thuộc lượt này đã kiểm tra.

## Timeline và cơ chế shutdown đã xác nhận

Arm trace ở monotonic 12425,755752778 s. Stop trigger 12426,763509390 s, receipt 12426,764843 s, ack 12426,765911307 s. Supervisor timer ghi downstream_stop ở 12426,802491493 s. Trong source CommandSafetySupervisor.downstream_stop gọi _disarm. Publish-return cuối ở 12431,630027802 s; supervisor_shutdown trace ở 12431,696331788 s. Watchdog emergency_stop/zero status còn được ghi tới 12432,518052 s. Các mốc monotonic tách biệt với ROS/Gazebo log UTC; không trừ trực tiếp hai clock domain để suy elapsed.

verify_gazebo_command_path.process đăng ký stop(child) vào ExitStack. stop gửi SIGINT cho process group, child.wait(timeout=7), khi TimeoutExpired thì SIGKILL cùng group và wait(timeout=3). Hàm không ghi signal events, wait outcomes, child.returncode hoặc escalation. Vì vậy harness exit 0 có thể đi qua cleanup thành công ở mức Python sau forced termination. Return code của wrapper timeout/launch cũng chưa chắc là exit code của Gazebo server con. Không có raw event để xác định SIGKILL có thực sự được dùng trong run_01.

Plugin destructor gọi StopTrace. StopTrace đánh dấu trace_stopping, đánh thức writer, join thread, rồi ghi watchdog_trace_summary lên stderr. Writer swap queue, ghi batch, flush, rồi kết thúc. Summary chỉ chứng minh đoạn đó hoàn tất khi nó thực sự được ghi. Không có marker/file completion độc lập trong run_01. Python trace_close chỉ enqueue sentinel, writer là daemon, không có join/completion receipt. Supervisor_shutdown event cho thấy trace body tới đoạn đó; không xác nhận mọi loại logger đã flush hoàn tất.

## Review validator

Validator v1 đặt thêm điều kiện missing_command ngay sau arm. Source safety chờ sample nhận sau armed_at và giữ zero khi stale_feedback. V2 sửa cách phân loại warm-up theo max_sample_age 300 ms, rồi yêu cầu missing_command liên tục. Đã kiểm tra _feedback_fault trả STALE_FEEDBACK trước nhánh xử lý candidate/action, nên trạng thái đó trả zero và không cho nonzero qua. V2 hợp lý với cơ chế source hiện tại, nhưng thay đổi được làm sau quan sát run_01 nên phải được review/đóng băng thành tiêu chí cho qualification mới. Không dùng nó để đổi run_01 thành PASS. Cả hai validator vẫn lưu outcome gốc, v2 vẫn không qua completeness.

## Phần tối thiểu cần sửa để kiểm chứng lượt sau

1. Harness cần ghi append-only cho từng PID/PGID/start time, signal được gửi, thời điểm monotonic, timeout, wait return và returncode, kể cả forced termination.
2. Cần có evidence hoàn tất writer drain/flush và số sequence/dropped của watchdog được persist vào artifact thuộc run. Nếu completion không xảy ra, validator phải BLOCKED/FAIL, không suy từ process disappearance.
3. Exit status hoặc supervisor launch event của Gazebo server cần được thu riêng với thứ tự stop/disarm/finalize/exit. Không tăng timeout chỉ để thu được PASS nếu chưa biết hợp đồng shutdown.
4. Cần kiểm tra tail/counters của Python daemon writer, tránh coi enqueue sentinel là completion.
5. Review lại initial warm-up rule trước khi đóng băng qualification mới.

Đây là đề xuất source correction, chưa áp dụng trong review này. Không có root cause runtime hoặc shutdown được chứng minh từ chỉ log thiếu. Threshold 300 ms và stop 0,85 s không tham gia việc sửa thu thập log. Một qualification mới cần cấu hình/validator final được đóng băng; chuỗi hiện tại đã dừng, không nối tiếp run_02.

## Trạng thái

Owner/armed-window/zero/stop trong raw evidence PASS. Evidence shutdown completeness BLOCKED. Historical 304,510 và 318,592 ms UNRESOLVED. 157 pytest, hai ROS build, syntax/diff checks từ cuối chu kỳ qualification là kết quả hiện tại vì review không đổi source. Exact Git status ở ai/evidence/prearm_qualification/git-status.txt, branch feat/gazebo-policy-adapter, HEAD 8d421dd0944b6ee0d47b216ff4b2f2617ccaa158. Không commit/push/merge.


## Attempt mới sau evidence-finalization instrumentation

Xem evidence_finalization_verification.md và ai/evidence/prearm_qualification_finalized. Fixture finalization riêng PASS; attempt mới freeze trước chạy có run_01 PASS, run_02 FAIL acceptance/lifecycle, run_03–10 NOT RUN. Run_02 đã arm zero-only một lần, lease max 140,857 ms, 438 publish calls/returns zero, không ghi expiry; tuy nhiên launch wrapper thoát 2 và Gazebo vẫn sống, thiếu watchdog summary. Chuỗi dừng, không retry. Gate 1 BLOCKED, chưa có 10/10 PASS.

Đã lưu original launch/server logs và process identities, thu dọn riêng Gazebo orphan của run_02. Lỗi helper chỉ chờ leader được xác nhận và sửa offline để chờ cả active group; forced termination vẫn là FAIL clean-exit contract. Test process con sống sau cha exit PASS. Current regression 161 pytest PASS, hai ROS builds, py_compile/diff check PASS; ai/evidence/cleanup_group_recovery chứa lệnh và exit. Sửa này chưa chạy lại integration; không relabel run_02 và không ghép attempt cũ. Historical 304,510/318,592 ms vẫn UNRESOLVED; nguyên nhân Gazebo shutdown chưa xác định. Không commit, push/merge hay motion.

# Kiểm kê phạm vi Stage C

## Cập nhật hiện hành — 2026-12-07

Người dùng đã yêu cầu tiếp tục đến khi hoàn tất Stage C-SIM, chốt protocol làm việc và cho phép Gazebo sau từng safety gate. B1b có limited technical PASS cho fixture và chuyển động giới hạn; điều hướng hoàn tất chưa được chứng minh. Stage C benchmark chưa bắt đầu. Protocol làm việc: 90 validation và 300 held-out (30/100 mỗi category), cùng scenario IDs cho Nav2/PPO/SAC; acceptance specification chính thức bên ngoài repo vẫn chưa xác minh. Chỉ Gazebo, không phần cứng thật. Các phần dưới đây ghi lại kiểm kê và quyết định tại thời điểm ban đầu; không được hiểu là trạng thái mới nhất.


## Cập nhật quyết định 2026-12-07

Người dùng yêu cầu chốt protocol và hoàn thành Stage C-SIM. Cấu hình làm việc hiện hành là [experiment_protocol.yaml](../configs/stage_c/experiment_protocol.yaml); chuyển động Gazebo được cho phép theo safety gate. B1b chỉ PASS giới hạn trên fixture, PPO/SAC chưa đến goal. Acceptance specification chính thức bên ngoài vẫn UNKNOWN. Các nhận định trạng thái cũ bên dưới được giữ để bảo toàn lịch sử và không thay thế cấu hình mới.

Ngày kiểm tra: 2026-12-06.

## Trạng thái hiện hành

Người dùng đã cung cấp handoff **Stage C-SIM — Gazebo Navigation Benchmark & Optimization** ngày 2026-12-06. Handoff này mô tả câu hỏi nghiên cứu và các tiêu chí **đề xuất**, đồng thời nói rõ chưa chứng minh có phê duyệt chính thức. Vì vậy, hiện đã có phạm vi kỹ thuật dự kiến để chuẩn bị offline; vẫn **chưa xác minh acceptance spec chính thức**.

- B1b có **PASS kỹ thuật giới hạn** trên fixture cô lập và cửa sổ chuyển động ngắn theo [completion review](b1b_completion_review.md). PPO/SAC không hoàn tất điều hướng tới đích.
- Stage C-SIM benchmark chuyển động: **NOT STARTED** tại lần cập nhật này. Gazebo motion được người dùng cho phép sau từng safety gate; phần cứng thật không được cho phép.
- Protocol làm việc hiện hành là 300 held-out test (100/category), 90 validation (30/category), và 80% overall point estimate kèm Wilson 95% CI. Đây không phải acceptance spec chính thức.
- Chuẩn bị metric và protocol offline có thể tiếp tục. Các bản nháp ở [Stage C protocol](stage_c_protocol/README.md); không được dùng chúng để tự cấp quyền chuyển động.

Phần kiểm kê dưới đây ghi lại lần tìm kiếm nguồn trong repository/handoff trước khi người dùng gửi context Stage C. Nó không còn có nghĩa là “không có bất kỳ mô tả Stage C nào”; nó chỉ cho thấy chưa tìm thấy specification chính thức trong các nguồn đã kiểm tra khi đó.


## Kết quả tìm kiếm

- Tìm trong toàn bộ Markdown của repository `~/robot_aplus_ws/repo`: không thấy tiêu đề Stage C, checklist C01–Cxx hoặc mô tả phạm vi “Stage C”.
- Tìm trong workspace handoff đang mở tại `C:\Users\Viet.Nguyen.Van\viet\RL`: có `TASK_CHECKLIST.md`, nhưng đó là checklist AI Integration Readiness T01–T26, mô tả audit/setup/plan ban đầu, không có Stage C. `CODEX_START_HERE.md` của handoff cũng yêu cầu dừng ở readiness và không implement; đây không phải định nghĩa Stage C hiện hành.
- Các báo cáo B1b mô tả B31–B92 và gate policy/safety nhưng không nêu Stage C.

## Quyết định tại thời điểm kiểm kê ban đầu (lịch sử)

Khi kiểm kê ban đầu được viết, Stage C được ghi **BLOCKED / scope unavailable; NOT RUN** do chưa có handoff Stage C. Trạng thái ấy đã được cập nhật bởi context người dùng ngày 2026-12-06 ở trên. Context mới vẫn chưa xác nhận task IDs chính thức, người duyệt hay ngưỡng nghiệm thu.


## Kiểm tra remote read-only bổ sung

Đã xem các remote-tracking refs hiện có (origin/main, hai nhánh Week 10/AI) và đường dẫn ai/docs của origin/main; không thấy Stage C checklist. ai/docs/integration_contract.md trên origin/main ghi rõ là draft/NOT implemented và mô tả interface/Week 11 Nav2 baseline, không gán task IDs hay acceptance criteria cho Stage C. GitHub issue list của repository trả về rỗng. Không fetch/checkout/chỉnh sửa main, không push/merge.

Điều còn thiếu để mở Stage C: chỉ thị/checklist chính thức kèm task IDs, tiêu chí nghiệm thu, giới hạn an toàn và deliverables.

## Trao đổi trong ChatGPT project RL

Đã gửi câu hỏi về checklist gốc vào cuộc trò chuyện Read Conversation Memory ngày 2026-12-06. Phản hồi cho biết chưa khôi phục được specification Stage C có nguồn, phiên bản và task ID. Đây là thông tin từ cuộc trò chuyện, chưa xác minh trên Jira. Nguồn: https://chatgpt.com/g/g-p-6b14fc51f730819187aa82f239978d04-rl/c/6b14fc93-3544-83ec-9b03-8a4f6b76165a

ChatGPT đề xuất sáu đầu việc chuẩn bị để chủ dự án xem xét.

| Mục đề xuất | Kết quả có thể thẩm định |
|---|---|
| P1. Tìm specification | Nguồn, phiên bản, scope, người chịu trách nhiệm và tiêu chí nghiệm thu. Ghi UNKNOWN cho trường thiếu. |
| P2. Đối chiếu blocker B1b | Mỗi kết quả dẫn tới run gốc và quyết định PASS, FAIL hoặc NOT RUN. |
| P3. Kiểm tra clock và feedback | Fixture cho thứ tự odom/clock, stale data, epoch và TF. |
| P4. Truy vết candidate tới lệnh cuối | Xác định điểm chấp nhận hoặc từ chối bằng dữ liệu thực tế, ghi rõ khoảng không thể ghép message. |
| P5. Đối chiếu watchdog và shutdown | Dẫn trace, cơ chế xác minh được và giới hạn cho từng run. |
| P6. Chuẩn bị hồ sơ review | Manifest, hash, lệnh tái lập, ma trận bằng chứng và rủi ro còn mở. |

P1–P6 là đề xuất. Task ID chính thức, phạm vi Stage C và tiêu chí nghiệm thu vẫn UNKNOWN. Số liệu B1b hiện hành lấy từ outcomes.json của batch prearm_cooperative_server_stop.


## Cập nhật sau kiểm định Gazebo UDP loopback

[Bằng chứng B1b hiện hành](loopback_motion_acceptance.md) ghi PASS cho preflight, xung dừng và hai phiên SAC/PPO tối đa 0,8 giây. Hai policy tiến về đích, chưa tới đích. Phạm vi nghiệm thu chính thức toàn bộ B1b và khởi chạy benchmark Stage C vẫn cần đối chiếu với tiêu chí dự án.

Handoff ngày 2026-12-06 đã bổ sung đề xuất kỹ thuật cho benchmark Gazebo, gồm Nav2/PPO/SAC, phân nhóm open/indoor/narrow, bộ kịch bản giữ riêng và metric SR, CR, TR, SPL. Đề xuất 150 kịch bản và các tiêu chí C-ENTRY được ghi là dự thảo. Chưa xác minh bản chính thức. Benchmark Stage C vẫn NOT RUN.

[Checklist Stage C-SIM](stage_c_checklist.md) đã được bàn giao ở dạng đề xuất. Tra cứu cụm Robot Aplus trong kết nối Jira/Confluence hiện có không trả về đặc tả. [Quyết định B1b mới nhất](b1b_completion_review.md) giữ gate chuyển động BLOCKED do expiry mới trước arm.



<!-- STAGE_C_C4_ASSESSMENT_2026_12_09 -->


## Cập nhật trạng thái thực nghiệm — 2026-12-09

Stage C-SIM đã có plan held-out bất biến v9, nhưng benchmark chưa hoàn tất: PPO/SAC có mỗi một successful episode trên cùng open layout; Nav2 attempt safety-aborted vì stale zero command. C3 mới có phân tích mô tả. C4 assessment đã được lập với quyết định NO-GO; không tuyên bố Stage C hoàn tất hoặc release-ready. Formal acceptance spec vẫn unverified. Xem [báo cáo C3](stage_c_c3_partial_analysis_2026-12-09.md) và [báo cáo C4](stage_c_c4_release_assessment_2026-12-09.md).

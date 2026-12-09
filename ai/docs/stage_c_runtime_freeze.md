# Snapshot runtime Stage C — 2026-12-08

**PASS**: 390 scenario và 39 world được xác minh lại bằng model đang qualification. `scenario_manifest.runtime_v4.yaml` giữ nguyên mọi ID, split, category, world/map hash, seed và start/goal của v3. Không chạy hoặc tuning trên held-out. Tất cả route vẫn khả thi; không route length nào đổi.

Hash source model hiện tại: `25c00179e6e4920c7f004ab4c02c02f11444e38c6e3927e7f6fc450064a638ff`. V3 được giữ nguyên. Hash v3 bao gồm cả Xacro simulation/safety plugin và đã lỗi thời; chưa tái lập được model source cũ tương ứng, nên physical equivalence với hash v3 được ghi **UNVERIFIED**, không suy diễn từ comment hay tên file.

Tách hash source khỏi hash canonical collision/inertial/joint XML. Snapshot expanded URDF, canonical physical model và runtime contract được giữ trong `ai/evidence/stage_c_runtime_freeze_20261208/` và `ai/configs/stage_c/runtime_contract.v4.yaml`.

Thân va chạm 0,34 × 0,24 m có bán kính ngoại tiếp 0,20808652 m. Bán kính quy hoạch làm tròn lên 0,209 m, giữ margin 0,05 m và grid 0,10 m. Không đổi hình học vật lý. Thuật toán reference thực tế là Dijkstra 8-connected, cấm cắt góc chéo; nhãn A-star trước đây được sửa. Đây là đường tham chiếu trên grid, không phải shortest path chính xác trong không gian liên tục. Nếu dùng SPL phải ghi rõ grid-reference SPL và giới hạn này.

Protocol làm việc chuyển draft.3 → draft.4 chỉ để tham chiếu manifest/model metadata mới; 300 held-out, 90 validation, goal 0,25 m, hold 1 s, timeout 120 s mô phỏng và mọi safety limit không đổi. Acceptance chính thức của capstone vẫn chưa xác minh; người dùng đã cho phép protocol làm việc Gazebo.

Lần freeze đầu **FAIL tĩnh** vì script giả định tên link `lower_deck_link`; model thực đặt các collision deck trong `base_link`. Chưa khởi động ROS/chuyển động. Script v2 kiểm tra collision kích thước thực và PASS; log FAIL vẫn giữ ở `freeze.log`, PASS ở `freeze.v2.log` và `freeze_verification.json`.

Nav2 config vẫn cần snapshot đồng nhất radius trước qualification của Nav2; không ghi C0/Stage C đã hoàn thành chỉ từ lần freeze này.

# Sửa phép tổng hợp age theo phase, không sửa safety limit

`ppo5_02` runtime PASS, audit cũ FAIL tại global source-age 323,568 ms. Các mẫu quá tuổi thuộc giai đoạn trước khi supervisor được tạo; current startup contract ghi riêng gap, chưa có publisher/arm và buộc bắt đầu lại toàn bộ 2 s freshness. Audit cũ áp cùng ngưỡng cho cả startup không điều khiển, trái với phân chia phase đã được thiết kế và test trước run này.

Audit mới giữ global maximum và mọi FAIL cũ, xác minh bằng monotonic cùng boot: mọi status trước supervisor chỉ awaiting_command/zero_only và wheel targets zero; từ event runtime_source_provenance đầu tiên của supervisor trở đi, cả receipt age và readiness-source age phải <=300 ms. Những mẫu sau đó không được miễn, kể cả stop/cleanup. Check arm/owner/deadline/trace/stopping khác giữ nguyên. Không chạy lại chuyển động để đổi nhãn. Rerun riêng audit offline ở file mới, output mới `independent_phase_aware_audit.json`; `ppo5.v2.outcome.json` và log AssertionError cũ vẫn FAIL.

Underlying startup gap origin, watchdog 304,510 ms và publish 318,592 ms lịch sử vẫn UNRESOLVED.

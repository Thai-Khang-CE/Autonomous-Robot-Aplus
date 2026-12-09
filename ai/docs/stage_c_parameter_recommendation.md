# Stage C-SIM: Khuyến nghị chốt các con số đánh giá

**Ngày rà soát:** 2026-12-07
**Quyết định thực thi:** Người dùng yêu cầu chốt giá trị và tiếp tục hoàn thành Stage C-SIM. Các số trong protocol hiện hành được chọn để dùng trong Gazebo, sau khi từng safety gate PASS. Acceptance specification chính thức của trường/dự án vẫn chưa xác minh; đây là protocol làm việc do người dùng chỉ định, không phải chứng nhận bên ngoài. Không điều khiển phần cứng thật.
**Trạng thái hiện hành (2026-12-07):** Người dùng đã chốt dùng các giá trị dưới đây làm protocol làm việc Stage C-SIM và cho phép thử Gazebo sau từng safety gate. Các giá trị đã được ghi vào ai/configs/stage_c/experiment_protocol.yaml. Đây không phải acceptance specification chính thức của trường/dự án; nguồn chính thức vẫn chưa xác minh. Không cho phép phần cứng thật.

## Các giá trị đã chốt cho protocol làm việc

| Thông số | Giá trị đã chốt cho protocol làm việc | Phạm vi áp dụng |
|---|---:|---|
| Bộ test held-out | **300 kịch bản**: 100 open, 100 indoor, 100 narrow | Mỗi phương pháp chạy cùng một danh sách scenario ID |
| Mục tiêu success rate hiện có | **80% điểm ước lượng tổng thể** | Báo kèm khoảng tin cậy; không diễn giải thành xác suất thật ≥80% |
| Checkpoint PPO/SAC | Đánh giá checkpoint đang có trước; nếu so sánh thuật toán, dùng **5 training seed độc lập mỗi thuật toán** | Một checkpoint chỉ hỗ trợ kết luận về checkpoint đó |
| Số lần chạy chính | **1 lần/scenario/checkpoint**, với chế độ inference cố định và được ghi lại | Cùng start, goal, world, seed giữa Nav2/PPO/SAC |
| Goal tolerance | **0.25 m** từ tâm base tới điểm đích | Bài toán point-goal; ghi lại yaw cuối nhưng không tính yaw vào success chính |
| Goal hold | **1.0 giây mô phỏng** liên tục trong vùng đích và đã dừng | v ≤ 0.003 m/s; ω ≤ 0.005 rad/s |
| Episode timeout | **120 giây mô phỏng**, giống nhau cho mọi phương pháp trên cùng scenario | Timeout dùng simulation time; safety watchdog dùng monotonic wall time riêng |
| Collision | Va chạm vật lý không mong muốn với vật cản/tường theo Gazebo contact/physics evidence | Loại tiếp xúc bình thường của bánh/đế với mặt đất; lưu riêng số contact |
| Báo cáo tỷ lệ | Wilson 95% CI cho tỷ lệ từng bộ; bootstrap phân tầng/cụm cho so sánh thuật toán | Không coi episode lặp trên cùng layout là mẫu độc lập |

Các giá trị này thay cho **đề xuất benchmark 150 (50 mỗi nhóm)** trong handoff như một phương án có độ chính xác tốt hơn nhưng vẫn hữu hạn cho đồ án. Các giá trị được áp dụng vào protocol thực thi trong ai/configs/stage_c/experiment_protocol.yaml; template vẫn giữ nguyên trạng thái chưa duyệt. Protocol làm việc không thay thế tiêu chí nghiệm thu chính thức.

## Vì sao chọn 300 kịch bản

Với success probability gần 0.80 và Wilson 95% interval hai phía:

| n | Thành công tại 80% | Wilson 95% CI | Nửa độ rộng xấp xỉ |
|---:|---:|---:|---:|
| 50 (mỗi nhóm trong đề xuất cũ) | 40/50 | 0.670–0.888 | 10.9 điểm % |
| 100 (mỗi nhóm đề xuất mới) | 80/100 | 0.711–0.867 | 7.8 điểm % |
| 300 (toàn bộ, cân bằng ba nhóm) | 240/300 | 0.751–0.841 | 4.5 điểm % |

Vì vậy **300 tổng / 100 mỗi nhóm** là lựa chọn cân bằng: ước lượng tổng thể có độ phân giải khoảng ±4.5 điểm phần trăm quanh 80%; từng nhóm vẫn chỉ có khoảng ±7.8 điểm. Kết quả theo nhóm nên được xem là chẩn đoán/ước lượng, không phải bằng chứng chính xác ±5 điểm.

Nếu yêu cầu là ±5 điểm phần trăm **riêng cho từng nhóm**, cần khoảng **246 scenario mỗi nhóm** khi tỷ lệ thật gần 80% (738 tổng). Đây là workload lớn hơn đáng kể. Nếu cần bảo đảm nửa độ rộng ±5 điểm mà tỷ lệ chưa biết, worst-case p=0.5 cần khoảng **381 mẫu mỗi nhóm** theo Wilson xấp xỉ. Các con số này giả định mẫu Bernoulli độc lập; nhiều start/goal trong cùng một layout có thể tương quan. Khi đó cần resample/ước lượng theo layout hoặc cluster, và CI thực tế có thể rộng hơn.

Mục tiêu 80% trong handoff hiện là mục tiêu roadmap chưa được phê duyệt. Khuyến nghị giữ nó là **ngưỡng điểm ước lượng tổng thể** và luôn công bố CI. Nếu chủ dự án muốn phát biểu mạnh hơn rằng success probability tổng thể tối thiểu 80% với độ tin cậy 95%, phải phê duyệt riêng cách diễn giải lower-bound. Theo Wilson CI hai phía 95%, với n=300 cần ít nhất 254 success (84.7%) để lower bound vượt 80%; 240/300 không đủ. Không được đổi ngưỡng sau khi đã nhìn kết quả.

## Seed và cách so sánh PPO/SAC

- **Đánh giá artifact hiện có:** chạy mỗi checkpoint đúng một lần trên 300 scenario chung, rồi kết luận về SHA-256 checkpoint cụ thể. Không gọi đây là so sánh tổng quát giữa hai thuật toán.
- **So sánh thuật toán:** đề xuất **5 training seed độc lập cho PPO và 5 cho SAC**, mỗi checkpoint đánh giá trên cùng 300 test scenario. Kèm 300 lượt Nav2 cùng danh sách test. Quy mô tối đa là 3,300 episode nếu mọi lượt đều chạy đến timeout: 1,500 PPO + 1,500 SAC + 300 Nav2, tương đương trần 110 giờ simulation time ở 120 s/episode. Giai đoạn đánh giá một checkpoint mỗi phương pháp có 900 episode, trần 30 giờ simulation time. Wall time còn phụ thuộc RTF. Đây là workload đề xuất tương lai, không phải việc đã chạy hoặc được phép train.
- Năm seed là một lựa chọn thực dụng cho capstone, không phải con số bảo đảm đủ power. Nghiên cứu về random seeds cho thấy sample size phụ thuộc effect size, variance và lỗi loại I/II; không có một số seed phổ quát. Nếu luận văn cần khẳng định chênh lệch nhỏ, hãy ước lượng variance trên validation rồi làm power analysis trước khi khóa số seed.
- Giữ nguyên scenario pairing giữa Nav2/PPO/SAC. Báo tỷ lệ thành công và Wilson interval theo checkpoint; so sánh chênh lệch bằng bootstrap theo scenario/layout và training seed, không coi toàn bộ tích Descartes seed × scenario là các mẫu hoàn toàn độc lập.
- Ghi chế độ deterministic/stochastic của policy và không trộn kết quả hai chế độ. Nếu chỉ dùng một checkpoint, bootstrap trên scenarios không tạo thêm biến thiên training-seed.

Các khuyến nghị này phù hợp với hướng báo interval estimates, stratified bootstrap và phân phối kết quả của RLiable; paper về random seeds nhấn mạnh phải chọn cỡ mẫu theo power/effect size, không theo quy tắc “3 seed là đủ”. [Schwarzer et al., NeurIPS 2021](https://proceedings.neurips.cc/paper/2021/hash/f514cec81cb148559cf475e7426eed5e-Abstract.html), [Colas et al., How Many Random Seeds?](https://arxiv.org/abs/1806.08295).

## Goal, hold và timeout

### Goal: bán kính 0.25 m

Dùng khoảng cách Euclid giữa `base_footprint` và goal ≤**0.25 m**. Nav2 Jazzy SimpleGoalChecker cũng dùng 0.25 m làm mặc định cho XY; đây là mốc tham chiếu để so sánh, không tự động biến thành yêu cầu chính thức. [Nav2 Jazzy SimpleGoalChecker](https://docs.nav2.org/jazzy/configuration_and_development/configuration_guide/core_servers/controller_server/controller_server_plugins/simple_goal_checker.html).

Mô hình collision hiện tại có lower-deck bounds ±0.17 m theo X và ±0.12 m theo Y, cho bán kính góc khoảng **0.208 m**. Các collision primitive còn lại nằm trong khoảng bao này. Đây là suy ra từ URDF prototype, không phải đo robot vật lý. Do vậy 0.25 m là dung sai điểm-goal có đối chiếu với model footprint; trước khi đóng băng phải xác nhận footprint từ collision geometry và frame goal thật.

Observation policy là goal-relative point navigation; do đó tiêu chí success chính nên là vị trí. Ghi final yaw và sai số yaw để phân tích. Nếu nhóm quyết định đây là goal-pose task, phải đổi tiêu chí cho **cả ba phương pháp** trước khi tạo held-out set; Nav2 hiện có mặc định yaw tolerance 0.25 rad, nhưng không nên áp yaw requirement một chiều cho Nav2 mà không áp tương đương cho PPO/SAC.

### Hold: 1.0 s mô phỏng và ngưỡng dừng đã có

Giữ robot trong bán kính 0.25 m tối thiểu **1.0 simulation second**, đồng thời vận tốc tuyến tính ≤0.003 m/s và vận tốc góc ≤0.005 rad/s. Hai ngưỡng vận tốc là giá trị đã dùng trong bộ qualification B1b; giữ nguyên chúng tránh tạo tiêu chuẩn stop mới cho Stage C. Với odometry 50 Hz, một giây chứa khoảng 50 mẫu; với LiDAR qualification 20 Hz, chứa 20 scan update. Dùng ground-truth pose để xác nhận vị trí, và odometry để đánh giá vận tốc; yêu cầu freshness và epoch hợp lệ. Nếu rate thực tế khác, hold vẫn được tính theo simulation time, không theo số callback.

### Timeout: 120 simulation seconds

World `aplus_indoor_world.sdf` có kích thước sàn 12×10 m, tường trong nằm xấp xỉ ±5 m, y ±4 m, nên đường chéo vùng trong khoảng 12.8 m. Ở giới hạn DiffDrive hiện tại 0.25 m/s, đường chéo lý tưởng mất khoảng 51.2 s trước khi tính tăng tốc, quay và vòng tránh vật cản. Timeout **120 simulation seconds** cho khoảng dư hơn hai lần đường chéo lý tưởng và hợp lý hơn 50 s của môi trường toy-2D cho các tình huống indoor/narrow. DiffDrive limits hiện tại trong Xacro là ±0.25 m/s, ±0.7 rad/s; gia tốc là ±0.12 m/s² và ±0.6 rad/s². Không dùng giới hạn toy-2D 0.35 m/s, 1.5 rad/s như limit Gazebo.

Trước khi freeze, kiểm tra từng route reference khả thi và chạy pilot được phê duyệt để xác nhận 120 s không cắt cụt route hợp lệ. Không tăng timeout sau khi xem held-out results. Timeout này chỉ là episode budget; watchdog 300 ms, emergency-stop 0.85 s và mọi abort safety giữ nguyên theo gate đã phê duyệt. Simulation time và monotonic wall time phải được báo tách biệt.

## Collision và phương pháp thống kê

Gazebo có Contact system/sensor để lấy contact từ physics; dùng contact/ground-truth evidence thay cho “LiDAR gần vật cản” làm nhãn collision. Định nghĩa filter trước: contact không mong muốn giữa collision geometry của robot với obstacle/boundary là collision; tiếp xúc bánh/đế với ground bị loại; lưu tổng contact events và cặp collision riêng. [Gazebo Harmonic Sensors: Contact sensor](https://gazebosim.org/docs/harmonic/sensors/).

Báo cáo tối thiểu:
- SR, collision episode rate, timeout rate, safety-abort rate và infrastructure failure rate với đúng mẫu số.
- Wilson 95% interval cho tỷ lệ từng checkpoint; không xóa infrastructure failures khỏi số lần đã thử.
- Với so sánh nhiều checkpoint/layout, stratified/cluster bootstrap, paired scenario differences, IQM/performance profile khi phù hợp.
- Outcome counts, CI coverage, safety events, path length, SPL coverage, time-to-goal và distribution theo từng nhóm.
- Phân biệt “đạt điểm ước lượng ≥80%” với “lower confidence bound ≥80%”.

NIST mô tả Wilson score interval như một phương pháp CI cho tỷ lệ; nghiên cứu RLiable khuyến cáo interval estimates và bootstrap phân tầng khi tổng hợp nhiều task/run. [NIST Engineering Statistics Handbook — Proportions](https://www.itl.nist.gov/div898/handbook/prc/section2/prc241.htm), [RLiable paper](https://proceedings.neurips.cc/paper/2021/hash/f514cec81cb148559cf475e7426eed5e-Abstract.html).

## Đối chiếu với benchmark và nghiên cứu tương tự

| Nguồn | Protocol/giá trị được công bố | Áp dụng cho Aplus |
|---|---|---|
| [Habitat Challenge 2020](https://aihabitat.org/challenge/2020/) | Chấm SPL; PointNav success nếu agent gọi STOP trong 0.36 m, tương đương 2 lần agent radius; mỗi submission đánh giá 1,000–2,000 episodes trong hạn mức 24 giờ. | Mốc tham khảo cho benchmark rộng, nhưng Habitat dùng embodied visual navigation và agent khác. 300 episodes phù hợp benchmark capstone có giới hạn tài nguyên, không phải quy mô leaderboard. Ngưỡng 0.36 m không chuyển thẳng sang Aplus. |
| [Zhao et al., ICCV 2021](https://openaccess.thecvf.com/content/ICCV2021/papers/Zhao_The_Surprising_Effectiveness_of_Visual_Odometry_Techniques_for_Embodied_PointGoal_Navigation_ICCV_2021_paper.pdf) | Dùng PointNav success trong 0.36 m (2× agent radius), SPL và SoftSPL; báo cáo trên tập scene chưa dùng khi train. | Củng cố việc phải định nghĩa tolerance theo embodiment và báo cả hiệu quả đường đi. |
| [Huynh et al., Robotics 2026](https://www.mdpi.com/2218-6581/15/7/125) | PPO-LSTM/robust navigation trong Gazebo và robot thật; 5 training seeds, 10 evaluation trials mỗi seed; báo success, path length, time-to-goal, collisions và độ phân tán. | Mốc gần với mobile-robot DRL: 5 seed là lựa chọn thực dụng đã được dùng, nhưng không chứng minh đủ power cho mọi hiệu ứng. 300 scenario duy nhất Aplus lớn hơn 10 lượt/seed về số episode; hai thiết kế lấy mẫu biến thiên khác nhau. |
| [ROSNavBench, Robotics 2026](https://www.mdpi.com/2218-6581/15/10/186) | So sánh planner-controller ROS 2/Nav2 trong hai scenario có kiểm soát; corridor configurations chạy 3 lần mỗi cấu hình ở simulation và hardware; ghi navigation time, path, safety, CPU/RAM. | Tham khảo tốt cho pipeline, paired start-goal và resource metrics. Ba lần ở corridor dễ không đủ để ước lượng SR trên nhiều obstacle layouts hoặc policy stochastic. |
| [A Simulation-Based Measurement Framework and Diagnostic Evidence, 2026](https://www.mdpi.com/2313-7673/11/12/873) | Báo cáo 60 trial chính trên một course cố định, chia cho bốn cấu hình; giữ riêng goal, contact, clearance, corridor deviation, stall và failure mode, kèm uncertainty. | Hỗ trợ giữ dữ liệu trial-level và phân tích failure nhiều metric. Course cố định và mục tiêu khác Aplus, nên 60 không phải cỡ mẫu để sao chép. |
| [RLiable, NeurIPS 2021](https://proceedings.neurips.cc/paper/2021/hash/f514cec81cb148559cf475e7426eed5e-Abstract.html) và [Colas et al. (2018)](https://arxiv.org/abs/1806.08295) | Khuyến nghị biểu diễn bất định bằng interval/stratified bootstrap; số seed phụ thuộc variance, effect size và power. | Giữ CI và phân tầng theo nhóm/layout/seed; không coi 5 seed là bảo đảm thống kê phổ quát. |
| [Jordan et al., ICML 2020](https://proceedings.mlr.press/v119/jordan20a.html) | Đề xuất đánh giá RL có tính đến bất định, môi trường và chi phí tuning; chỉ báo kết quả sau khi tune có thể thiên lệch. | Freeze validation/test split; công bố công sức tuning và giữ test held-out không tham gia tối ưu. |

### Kết luận sau đối chiếu

- **Giữ 300 scenario held-out (100 mỗi category)** làm mức đề xuất mặc định cho Aplus. Đây là mức benchmark nội bộ có thể quản lý và cho CI tổng thể hữu ích; nó thấp hơn benchmark challenge quy mô Habitat và không nên dùng để tuyên bố độ chính xác cao cho từng category.
- **Giữ 5 training seeds** cho một so sánh PPO-vs-SAC ở cấp thuật toán như mức tối thiểu thực dụng, kèm stratified/cluster bootstrap và limitation rõ ràng. Nếu chỉ có một checkpoint PPO và một SAC, chỉ báo cáo kết quả của đúng hai artifact đó. Không lấy 300 scenario thay cho nhiều training seed.
- **Giữ một lần mỗi scenario cho primary evaluation chỉ khi inference được cố định/deterministic.** Nếu policy sampling ngẫu nhiên ở runtime, phải khóa evaluation seed và bổ sung lặp để tách biến thiên hành động khỏi biến thiên layout; đừng gộp lặp đó như các world độc lập.
- **Giữ goal tolerance 0.25 m.** PointNav literature dùng cả 0.2 m lẫn 0.36 m tùy benchmark/embodiment; 0.25 m của Aplus gần Nav2 XY default và gần kích thước bounding radius suy từ URDF, nên hợp lý hơn việc sao chép một ngưỡng Habitat.
- **Giữ 120 s là timeout dự thảo, không phải giá trị có chuẩn thống nhất trong literature.** Một số benchmark giới hạn theo số bước/action hoặc tổng compute budget; robot paper khác đo time-to-goal theo world/task riêng. Vì vậy 120 s cần được xác nhận trong pilot được duyệt, trước khi khóa held-out protocol.
- Goal hold 1 s và ngưỡng vận tốc B1b là điều kiện hoàn tất/dừng dành cho robot Aplus; không phải quy tắc chung của Habitat hay các benchmark navigation khác.

## Điều kiện để chuyển đề xuất thành protocol

Trước bất kỳ Stage C motion benchmark nào:

1. Chủ dự án xác nhận đây là Stage C-SIM và duyệt phiên bản acceptance spec.
2. B1b gate và phạm vi pilot chuyển động được duyệt riêng; tài liệu này không tự mở gate.
3. Chốt world, collision filter, footprint, observation/action contract, checkpoint hashes, scenario manifest, inference mode và timeout.
4. Chạy pilot nhỏ theo safety authorization, chỉ dùng để kiểm tra feasibility/logging; không tính vào held-out.
5. Khóa test manifest và rule phân tích trước khi chạy tập held-out.

### Trạng thái thực hiện

- Nghiên cứu nguồn và tính toán CI: **DONE trong tài liệu này**.
- Protocol Stage C chính thức/được duyệt: **NOT DONE**.
- Chuẩn bị thêm template/code: **NOT RUN trong tác vụ này**.
- Stage C benchmark/motion/training: **NOT RUN, chưa được phép**.
- B1b blocker: tài liệu này không thay đổi hay tuyên bố đã gỡ blocker.

## Nguồn trong repository đã đối chiếu

- `src/robot_aplus_description/urdf/mobile_robot.urdf.xacro`: prototype collision geometry.
- `src/robot_aplus_simulation/urdf/simulation.urdf.xacro`: DiffDrive limits, acceleration và LiDAR.
- `src/robot_aplus_simulation/worlds/aplus_indoor_world.sdf`: kích thước world và tường.
- `ai/scripts/qualify_gazebo_stop.py`: stop thresholds hiện có (0.003 m/s, 0.005 rad/s), dwell qualification 0.20 s.
- `ai/configs/environment.yaml`: toy-2D thông số 0.35 m/s, 1.5 rad/s, 50 s; các thông số này **không** được dùng làm Gazebo acceptance values.


## Nguồn nghiên cứu đã rà soát cho quyết định

- Habitat Challenge 2020 định nghĩa PointNav success tại bán kính 0,36 m (2 lần bán kính agent) và dùng SPL. Đây là tham chiếu metric/tolerance, không phải cỡ mẫu phù hợp trực tiếp cho Robot Aplus: [Habitat Challenge 2020](https://aihabitat.org/challenge/2020/).
- Phân tích đánh giá deep RL cảnh báo kết luận thay đổi đáng kể khi chỉ dùng ít lần chạy; vì thế báo cáo tách kết quả checkpoint hiện có khỏi phát biểu ở cấp thuật toán và luôn giữ bất định thống kê: [Agarwal et al., Deep Reinforcement Learning at the Edge of the Statistical Precipice](https://proceedings.neurips.cc/paper/2021/hash/f514cec81cb148559cf475e7426eed5e-Abstract.html), [Colas et al., How Many Random Seeds?](https://arxiv.org/abs/1806.08295).
- Bộ quy tắc Wilson được dùng cho khoảng tin cậy của tỷ lệ nhị phân; n=300 cho sai số xấp xỉ ±4,5 điểm phần trăm quanh p=0,8 nếu các episode độc lập. Vì các episode có thể cùng world/layout, protocol yêu cầu bootstrap theo scenario/layout thay vì coi các lần trong một layout là mẫu độc lập: [NIST Engineering Statistics Handbook — Wilson interval](https://www.itl.nist.gov/div898/handbook/prc/section2/prc241.htm).
- Tolerance 0,25 m là quyết định riêng cho prototype Robot Aplus có bán kính footprint xấp xỉ 0,21 m và task point-goal; không được suy ra trực tiếp từ Habitat. Goal hold 1,0 s và stopped thresholds đến từ protocol safety/project state. Episode timeout 120 s mô phỏng được chọn để đủ thời gian cho đường đi trong world indoor bounded, không đổi watchdog wall-time 300 ms hoặc emergency-stop 0,85 s.
- 300 test scenario (100/category) là lựa chọn cân bằng workload và độ chính xác tổng thể, không phải con số “chuẩn ngành” duy nhất. 90 validation scenario (30/category) được giữ riêng cho cấu hình/tuning; 300 test ID phải được freeze trước khi xem kết quả test. Năm training seeds là mức tối thiểu thực dụng cho claim so sánh thuật toán, không bảo đảm power thống kê; nếu chỉ dùng checkpoint lịch sử thì chỉ kết luận về các artifact đó.

## Addendum 2026-12-07 — QA layout diversity trước benchmark

QA tĩnh phát hiện manifest đầu tiên có map geometry lặp trong 6/30 held-out layouts (open 10 unique, indoor 8, narrow 6). Không có validation tuning hoặc held-out episode nào đã dùng danh sách đó. Generator đã được sửa để reject duplicate world hashes trong cùng split/category, và v2 thay thế artifact trước khi chạy episode.

Manifest v3 giữ nguyên lựa chọn **300 test scenario, 100/category**, nhưng phân bổ thành 10 world layout duy nhất/category, 10 start/goal scenarios trên mỗi world. 90 validation scenarios ở 9 world layouts (3/category). 39/39 SDF, map/world hashes, package-share paths và feasible route references PASS; xem stage_c_execution_status.md cùng evidence/stage_c_finalization_20261207_01/. Cluster unit cho bootstrap là world_sha256. Với 10 world clusters/category, sample count không đồng nghĩa 100 world độc lập; category/generalization CI phải nêu giới hạn này.

Lựa chọn 300 vẫn là mức phù hợp cho workload capstone nếu mục tiêu là ước lượng tổng thể kèm bất định, không phải leaderboard-precision. Nghiên cứu DRL mobile robot năm 2026 dùng 5 training seed và 10 evaluation trials trong các điều kiện/world của họ; ROSNavBench báo cáo ba lần cho các cấu hình corridor được kiểm soát; một framework safety-aware gần đây dùng 60 trials chính trên course cố định. Đây là các thiết kế khác nhau, không tạo ra một N chuẩn chung. Chúng ủng hộ việc lặp, ghi dữ liệu trial-level và phân tích uncertainty; không chứng minh 300 là đủ cho mọi claim. Chính thức acceptance spec của dự án vẫn chưa xác minh.

Phần metric offline cũng có hàm paired success-rate difference bootstrap: so sánh cùng scenario IDs, stratify ba category, resample theo SHA-256 world, báo số cluster và cặp infrastructure bị loại/không đồng thuận. Unit test kiểm tra deterministic seed, category/world mismatch và thiếu world clusters. Dùng 10,000 resamples trong protocol; interval vẫn cần được diễn giải dè dặt khi chỉ có 10 map clusters/category.


Manifest v2 được supersede trước bất kỳ evaluation nào: code review cho thấy các file path không đúng quy ước package-share của runner/launch. Manifest v3 chỉ thay đường dẫn package artifact; geometry, scenario IDs/seeds và test design được freeze cùng các hash trong protocol v3. Không có tuning hoặc held-out episode trên v1/v2/v3.

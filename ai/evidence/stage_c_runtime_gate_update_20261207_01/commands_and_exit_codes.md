# Lệnh và mã thoát

- Default zero pre-arm _01: Python import dừng trước ROS/Gazebo; exit 1.
- Default zero pre-arm _02: runner exit_code.txt = 0 / result PASS; outer wrapper báo 1 sau lỗi exit CR; không ảnh hưởng kết quả runner.
- Default zero abort guard _01: runner/process exit 0 / result PASS.
- Default bounded motion stop _01: runner exit 1 / result FAIL no odometry motion before fault.
- Historical D3D12 zero-prearm _04: result FAIL scan_stale; giữ nguyên logs.

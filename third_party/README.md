# Nguồn dependency đã sửa trong quá trình tích hợp

Đây là bản sao source input của hai dependency đã dùng ở các overlay kiểm định local, không phải binary build hoặc bản ROS đã cài bị sửa.

- ros_gz_bridge1.0.25: command-path tracing/diagnostic bridge. Source gốc local: `~/robot_aplus_ws/bridge_diagnostic/ros_gz_bridge`.
- nav2_lifecycle_manager1.3.14: lifecycle/shutdown fix của overlay đã kiểm định. Source gốc local nằm trong `verification_artifacts/stage_c_nav2_lifecycle_fix_20261207_01/src/`.
- source_manifest.json ghi SHA256 từng file; đã so byte-for-byte với input local. LICENSE Apache2.0 và copyright headers được giữ.

Packages robot chính vẫn build với `colcon build --base-paths src`. Khi cần tái tạo dependency overlay, build riêng bằng colcon với `--base-paths third_party/ros_gz_bridge third_party/nav2_lifecycle_manager --cmake-args -DBUILD_TESTING=OFF` sau khi source ROS2 Jazzy và dependencies được khai báo trong package.xml.

Binary hash có thể khác khi đổi toolchain/build path. Phải kiểm định lại actual loader/clock/zero-only/safety trên môi trường đích và cập nhật qualification evidence hợp lệ; không tắt runtime dependency guard để qua gate. Việc đưa source lên remote không chứng minh nghiệm thu StageC.

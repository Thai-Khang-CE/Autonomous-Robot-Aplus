// Read-only localization input transport with real RMW publisher identities.
#include <sys/syscall.h>
#include <time.h>
#include <unistd.h>

#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <cstdlib>
#include <deque>
#include <fstream>
#include <geometry_msgs/msg/pose_with_covariance_stamped.hpp>
#include <iostream>
#include <mutex>
#include <nlohmann/json.hpp>
#include <rclcpp/rclcpp.hpp>
#include <string>
#include <tf2_msgs/msg/tf_message.hpp>
#include <thread>
#include <vector>

namespace
{
using Json = nlohmann::json;
int64_t MonotonicNs()
{
  timespec value{};
  if (::clock_gettime(CLOCK_MONOTONIC, &value) != 0) {
    throw std::runtime_error("CLOCK_MONOTONIC unavailable");
  }
  return static_cast<int64_t>(value.tv_sec) * 1000000000LL + value.tv_nsec;
}
int64_t ThreadCpuNs() noexcept
{
  timespec value{};
  if (::clock_gettime(CLOCK_THREAD_CPUTIME_ID, &value) != 0) return -1;
  return static_cast<int64_t>(value.tv_sec) * 1000000000LL + value.tv_nsec;
}
int64_t KernelTid() noexcept
{
  const auto tid = ::syscall(SYS_gettid);
  return tid > 0 ? static_cast<int64_t>(tid) : -1;
}
Json ThreadSchedStat(int64_t tid)
{
  if (tid <= 0) return nullptr;
  std::ifstream input("/proc/self/task/" + std::to_string(tid) + "/schedstat");
  uint64_t runtime_ns = 0;
  uint64_t runqueue_wait_ns = 0;
  uint64_t timeslices = 0;
  if (!(input >> runtime_ns >> runqueue_wait_ns >> timeslices)) return nullptr;
  return {{"runtime_ns", runtime_ns},
          {"runqueue_wait_ns", runqueue_wait_ns},
          {"timeslices", timeslices}};
}
class Output
{
public:
  Output()
  {
    std::ifstream input("/proc/sys/kernel/random/boot_id");
    std::getline(input, boot_id_);
    if (boot_id_.empty()) throw std::runtime_error("boot ID unavailable");
    const char * scheduler_trace = std::getenv("ROBOT_APLUS_LOCALIZATION_SCHED_TRACE");
    scheduler_trace_enabled_ = scheduler_trace != nullptr && std::string(scheduler_trace) == "1";
    writer_ = std::thread([this] { Write(); });
  }
  ~Output() { Close(); }
  void Close()
  {
    {
      std::lock_guard<std::mutex> guard(mutex_);
      stopping_ = true;
    }
    wake_.notify_all();
    if (writer_.joinable()) writer_.join();
  }
  void Emit(Json value, const rclcpp::MessageInfo * info = nullptr)
  {
    // Capture receipt before serialization or queue processing.
    value["monotonic_ns"] = MonotonicNs();
    value["clock"] = "CLOCK_MONOTONIC";
    value["boot_id"] = boot_id_;
    value["pid"] = ::getpid();
    if (scheduler_trace_enabled_) {
      const int64_t diagnostic_wall_start_ns = MonotonicNs();
      const int64_t diagnostic_thread_cpu_start_ns = ThreadCpuNs();
      const int64_t emitter_tid = KernelTid();
      const Json schedstat = ThreadSchedStat(emitter_tid);
      const int64_t emitter_thread_cpu_ns = ThreadCpuNs();
      const int64_t diagnostic_wall_end_ns = MonotonicNs();
      const int64_t diagnostic_thread_cpu_end_ns = ThreadCpuNs();
      value["diagnostic_scheduler_trace"] = true;
      value["emitter_tid"] = emitter_tid > 0 ? Json(emitter_tid) : Json(nullptr);
      value["emitter_thread_cpu_ns"] =
          emitter_thread_cpu_ns >= 0 ? Json(emitter_thread_cpu_ns) : Json(nullptr);
      value["emitter_schedstat"] = schedstat;
      value["scheduler_trace_wall_ns"] = diagnostic_wall_end_ns - diagnostic_wall_start_ns;
      value["scheduler_trace_thread_cpu_ns"] =
          diagnostic_thread_cpu_start_ns >= 0 && diagnostic_thread_cpu_end_ns >= 0
              ? Json(diagnostic_thread_cpu_end_ns - diagnostic_thread_cpu_start_ns)
              : Json(nullptr);
    }
    if (info) {
      const auto & metadata = info->get_rmw_message_info();
      value["publisher_gid"] = std::vector<uint8_t>(std::begin(metadata.publisher_gid.data),
                                                    std::end(metadata.publisher_gid.data));
      value["rmw_gid_storage_size"] = RMW_GID_STORAGE_SIZE;
      // Preserve middleware timestamps as raw diagnostics; do not compare their
      // origin against CLOCK_MONOTONIC or use them for command expiration.
      value["middleware_source_timestamp"] = metadata.source_timestamp;
      value["middleware_received_timestamp"] = metadata.received_timestamp;
    }
    std::lock_guard<std::mutex> guard(mutex_);
    if (queue_.size() >= 512 || failed_.load()) {
      failed_.store(true);
      rclcpp::shutdown();
      return;
    }
    value["sequence"] = ++sequence_;
    queue_.push_back(std::move(value));
    wake_.notify_one();
  }
  bool HasFailed() const { return failed_.load(); }

private:
  void Write()
  {
    while (true) {
      std::deque<Json> batch;
      bool stopping;
      {
        std::unique_lock<std::mutex> guard(mutex_);
        wake_.wait(guard, [this] { return stopping_ || !queue_.empty(); });
        batch.swap(queue_);
        stopping = stopping_;
      }
      for (const auto & value : batch) {
        std::cout << value.dump() << '\n';
      }
      std::cout.flush();
      if (!std::cout.good()) {
        failed_.store(true);
        rclcpp::shutdown();
        return;
      }
      if (stopping) return;
    }
  }
  std::string boot_id_;
  std::mutex mutex_;
  std::condition_variable wake_;
  std::deque<Json> queue_;
  std::thread writer_;
  std::atomic<bool> failed_{false};
  uint64_t sequence_{0};
  bool scheduler_trace_enabled_{false};
  bool stopping_{false};
};
Json TransformPayload(const geometry_msgs::msg::TransformStamped & value)
{
  return {{"frame_id", value.header.frame_id},
          {"child_frame_id", value.child_frame_id},
          {"stamp_sec", value.header.stamp.sec},
          {"stamp_nanosec", value.header.stamp.nanosec},
          {"translation",
           {value.transform.translation.x, value.transform.translation.y,
            value.transform.translation.z}},
          {"rotation",
           {value.transform.rotation.x, value.transform.rotation.y, value.transform.rotation.z,
            value.transform.rotation.w}}};
}
}  // namespace
int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  try {
    Output output;
    auto node =
        std::make_shared<rclcpp::Node>("localization_input_monitor_" + std::to_string(::getpid()));
    auto tf = node->create_subscription<tf2_msgs::msg::TFMessage>(
        "/tf", rclcpp::SensorDataQoS(),
        [&output](const tf2_msgs::msg::TFMessage::ConstSharedPtr message,
                  const rclcpp::MessageInfo & info) {
          Json values = Json::array();
          for (const auto & item : message->transforms) {
            if (item.header.frame_id == "map" && item.child_frame_id == "odom") {
              values.push_back(TransformPayload(item));
            }
          }
          if (!values.empty())
            output.Emit({{"event", "map_odom_transform"}, {"transforms", values}}, &info);
        });
    auto pose = node->create_subscription<geometry_msgs::msg::PoseWithCovarianceStamped>(
        "/amcl_pose", rclcpp::SensorDataQoS(),
        [&output](const geometry_msgs::msg::PoseWithCovarianceStamped::ConstSharedPtr message,
                  const rclcpp::MessageInfo & info) {
          const auto & p = message->pose.pose.position;
          const auto & q = message->pose.pose.orientation;
          output.Emit({{"event", "amcl_pose"},
                       {"frame_id", message->header.frame_id},
                       {"stamp_sec", message->header.stamp.sec},
                       {"stamp_nanosec", message->header.stamp.nanosec},
                       {"position", {p.x, p.y, p.z}},
                       {"rotation", {q.x, q.y, q.z, q.w}},
                       {"covariance", message->pose.covariance}},
                      &info);
        });
    auto health = node->create_wall_timer(std::chrono::milliseconds(100), [&output, &tf, &pose] {
      output.Emit({{"event", "monitor_heartbeat"},
                   {"tf_matched_publishers", tf->get_publisher_count()},
                   {"pose_matched_publishers", pose->get_publisher_count()}});
    });
    output.Emit({{"event", "monitor_ready"},
                 {"node", node->get_name()},
                 {"rmw_gid_storage_size", RMW_GID_STORAGE_SIZE},
                 {"is_read_only", true}});
    rclcpp::spin(node);
    output.Emit({{"event", "monitor_stopped"}});
    output.Close();
    if (rclcpp::ok()) rclcpp::shutdown();
    return output.HasFailed() ? 2 : 0;
  } catch (const std::exception & error) {
    std::cerr << "localization_input_monitor: " << error.what() << '\n';
    if (rclcpp::ok()) rclcpp::shutdown();
    return 1;
  }
}

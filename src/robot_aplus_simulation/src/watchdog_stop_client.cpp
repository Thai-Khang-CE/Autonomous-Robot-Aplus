// Prepared, single-use native stop client. Never publishes commands or arms.
// The empty read-only probe exercises the exact StringMsg request/reply path.
#include <fcntl.h>
#include <gz/msgs/stringmsg.pb.h>
#include <poll.h>
#include <sys/syscall.h>
#include <time.h>
#include <unistd.h>

#include <cerrno>
#include <cstdint>
#include <cstdlib>
#include <fstream>
#include <gz/transport/Node.hh>
#include <iostream>
#include <nlohmann/json.hpp>
#include <string>

namespace
{
constexpr unsigned int kRequestTimeoutMs = 1500;
constexpr int64_t kWaitTimeoutNs = 900LL * 1000000000LL;
int64_t Now()
{
  timespec value{};
  if (::clock_gettime(CLOCK_MONOTONIC, &value) != 0) return -1;
  return static_cast<int64_t>(value.tv_sec) * 1000000000LL + value.tv_nsec;
}
bool Valid(const std::string &value, bool service)
{
  return !value.empty() && (!service || value.front() == '/') &&
         value.find_first_not_of(
             service ? "abcdefghijklmnopqrstuvwxyzABCDEFGHIJKLMNOPQRSTUVWXYZ0123456789_/"
                     : "abcdefghijklmnopqrstuvwxyzABCDEFGHIJKLMNOPQRSTUVWXYZ0123456789_-") ==
             std::string::npos;
}
class Trace
{
public:
  Trace(int fd, const std::string &boot, const std::string &service)
      : fd_(fd), boot_(boot), service_(service)
  {
  }
  ~Trace() { ::close(fd_); }
  bool Emit(const std::string &event, nlohmann::json fields = nlohmann::json::object(),
            int64_t timestamp = -1)
  {
    fields["event"] = event;
    fields["sequence"] = ++sequence_;
    fields["clock"] = "CLOCK_MONOTONIC";
    fields["monotonic_ns"] = timestamp < 0 ? Now() : timestamp;
    fields["boot_id"] = boot_;
    fields["pid"] = ::getpid();
    fields["tid"] = ::syscall(SYS_gettid);
    fields["service"] = service_;
    fields["timeout_ms"] = kRequestTimeoutMs;
    const auto line = fields.dump() + "\n";
    size_t offset = 0;
    while (offset < line.size()) {
      const auto count = ::write(fd_, line.data() + offset, line.size() - offset);
      if (count < 0 && errno == EINTR) continue;
      if (count <= 0) return false;
      offset += static_cast<size_t>(count);
    }
    return true;
  }

private:
  int fd_;
  uint64_t sequence_{0};
  std::string boot_;
  std::string service_;
};
}  // namespace
int main(int argc, char **argv)
{
  if (argc != 3) {
    std::cerr << "usage: watchdog_stop_client SERVICE TRACE_JSONL\n";
    return 2;
  }
  const std::string service(argv[1]);
  const char *partition = std::getenv("GZ_PARTITION");
  if (!Valid(service, true) || !partition || !*partition) return 2;
  std::ifstream bootFile("/proc/sys/kernel/random/boot_id");
  std::string boot;
  std::getline(bootFile, boot);
  if (boot.empty()) return 2;
  // Exclusive creation prevents old evidence from being truncated or reused.
  const int fd = ::open(argv[2], O_WRONLY | O_CREAT | O_EXCL | O_CLOEXEC, 0600);
  if (fd < 0) return 2;
  Trace trace(fd, boot, service);
  if (!trace.Emit("stop_client_start", {{"single_use", true}})) return 2;
  gz::transport::Node node;
  gz::msgs::StringMsg probe, response;
  bool serviceSuccess = false;
  const auto probeStarted = Now();
  const bool executed = node.Request(service, probe, kRequestTimeoutMs, response, serviceSuccess);
  const auto probeCompleted = Now();
  const bool ready = executed && serviceSuccess && response.data() == "invalid_stop_event";
  if (!trace.Emit("stop_probe_result", {{"request_data", ""},
                                        {"request_executed", executed},
                                        {"service_success", serviceSuccess},
                                        {"response_data", response.data()},
                                        {"ready", ready},
                                        {"started_ns", probeStarted},
                                        {"completed_ns", probeCompleted},
                                        {"retry_count", 0}}))
    return 2;
  if (!ready) return 3;
  if (!trace.Emit("stop_client_ready", {{"read_only_probe", true}})) return 2;

  // A pipe has no stale trigger file. EOF cancels without a request. A bounded
  // poll avoids filesystem polling throughout the episode.
  const auto deadline = Now() + kWaitTimeoutNs;
  std::string token;
  bool complete = false;
  while (Now() < deadline && token.size() <= 64) {
    pollfd input{STDIN_FILENO, POLLIN, 0};
    const auto remaining = deadline - Now();
    if (remaining <= 0) break;
    const int result = ::poll(&input, 1, static_cast<int>((remaining + 999999) / 1000000));
    if (result < 0 && errno == EINTR) continue;
    if (result <= 0 || !(input.revents & (POLLIN | POLLHUP))) break;
    char value = 0;
    const auto count = ::read(STDIN_FILENO, &value, 1);
    if (count < 0 && errno == EINTR) continue;
    if (count != 1) break;
    if (value == '\n') {
      complete = true;
      break;
    }
    token.push_back(value);
  }
  if (!complete || token.size() > 64 || !Valid(token, false)) {
    trace.Emit("stop_trigger_rejected", {{"single_use", true}, {"request_sent", false}});
    return 4;
  }

  gz::msgs::StringMsg request;
  request.set_data(token);
  response.Clear();
  serviceSuccess = false;
  const auto started = Now();
  // No trace/file I/O on the request's critical path. The start record is
  // exported after return with its original timestamp; a crash may omit it.
  const bool stopExecuted =
      node.Request(service, request, kRequestTimeoutMs, response, serviceSuccess);
  const auto completed = Now();
  const bool accepted = stopExecuted && serviceSuccess && response.data() == token;
  const bool startWritten = trace.Emit(
      "stop_request_start",
      {{"event_id", token}, {"retry_count", 0}, {"exported_after_return", true}}, started);
  const bool resultWritten = trace.Emit("stop_request_result",
                                        {{"event_id", token},
                                         {"request_executed", stopExecuted},
                                         {"service_success", serviceSuccess},
                                         {"response_data", response.data()},
                                         {"accepted", accepted},
                                         {"retry_count", 0},
                                         {"started_ns", started},
                                         {"completed_ns", completed},
                                         {"latency_ns", completed - started}},
                                        completed);
  return accepted && startWritten && resultWritten ? 0 : 5;
}

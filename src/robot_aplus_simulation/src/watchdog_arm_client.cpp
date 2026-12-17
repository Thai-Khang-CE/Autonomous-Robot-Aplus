// Persistent native Gazebo Transport client for one explicit downstream arm request.
// A single read-only false request warms service discovery; the true request is single-use.
#include <gz/msgs/boolean.pb.h>
#include <sys/syscall.h>
#include <time.h>
#include <unistd.h>

#include <chrono>
#include <cstdint>
#include <cstdlib>
#include <fstream>
#include <gz/transport/Node.hh>
#include <iostream>
#include <string>
#include <thread>

namespace
{
constexpr unsigned int kServiceTimeoutMs = 1500;
constexpr auto kTriggerTimeout = std::chrono::seconds(8);

int64_t MonotonicNs()
{
  timespec now{};
  if (::clock_gettime(CLOCK_MONOTONIC, &now) != 0) return -1;
  return static_cast<int64_t>(now.tv_sec) * 1000000000LL + now.tv_nsec;
}

bool ValidService(const std::string &service)
{
  return !service.empty() && service.front() == '/' &&
         service.find_first_not_of(
             "abcdefghijklmnopqrstuvwxyzABCDEFGHIJKLMNOPQRSTUVWXYZ0123456789_/") ==
             std::string::npos;
}

void Trace(std::ofstream &output, uint64_t &sequence, const std::string &event,
           const std::string &fields)
{
  output << "{\"sequence\":" << ++sequence << ",\"event\":\"" << event
         << "\",\"clock\":\"CLOCK_MONOTONIC\",\"monotonic_ns\":" << MonotonicNs()
         << ",\"boot_id\":\"";
  std::ifstream bootFile("/proc/sys/kernel/random/boot_id");
  std::string boot;
  std::getline(bootFile, boot);
  output << boot << "\",\"pid\":" << ::getpid() << ",\"tid\":" << ::syscall(SYS_gettid);
  if (!fields.empty()) output << "," << fields;
  output << "}\n";
  output.flush();
}
}  // namespace

int main(int argc, char **argv)
{
  if (argc != 4) {
    std::cerr << "usage: watchdog_arm_client SERVICE ARM_TRIGGER TRACE_JSONL\n";
    return 2;
  }
  const std::string service = argv[1];
  const std::string triggerPath = argv[2];
  const std::string tracePath = argv[3];
  const char *partition = std::getenv("GZ_PARTITION");
  if (!ValidService(service) || triggerPath.empty() || tracePath.empty() || partition == nullptr ||
      *partition == '\0') {
    std::cerr << "isolated GZ_PARTITION, service and paths are required\n";
    return 2;
  }
  std::ifstream bootFile("/proc/sys/kernel/random/boot_id");
  std::string boot;
  std::getline(bootFile, boot);
  if (boot.empty()) return 2;
  std::ifstream existingTrace(tracePath);
  if (existingTrace.good()) {
    std::cerr << "refusing to append to an existing arm trace\n";
    return 2;
  }
  std::ofstream trace(tracePath, std::ios::out | std::ios::trunc);
  if (!trace.good()) return 2;
  uint64_t sequence = 0;
  Trace(trace, sequence, "arm_client_start",
        "\"service\":\"" + service +
            "\",\"request_timeout_ms\":" + std::to_string(kServiceTimeoutMs));

  gz::transport::Node node;
  gz::msgs::Boolean request;
  gz::msgs::Boolean response;
  bool serviceSuccess = false;
  request.set_data(false);
  const auto warmupStarted = MonotonicNs();
  Trace(trace, sequence, "warmup_request_start", "\"request_data\":false");
  const bool warmupExecuted =
      node.Request(service, request, kServiceTimeoutMs, response, serviceSuccess);
  const auto warmupCompleted = MonotonicNs();
  const bool warmupReady = warmupExecuted && serviceSuccess && !response.data();
  Trace(trace, sequence, "warmup_request_result",
        "\"request_data\":false,\"request_executed\":" +
            std::string(warmupExecuted ? "true" : "false") +
            ",\"service_success\":" + (serviceSuccess ? "true" : "false") +
            ",\"response_data\":" + (response.data() ? "true" : "false") + ",\"started_ns\":" +
            std::to_string(warmupStarted) + ",\"completed_ns\":" + std::to_string(warmupCompleted) +
            ",\"latency_ns\":" + std::to_string(warmupCompleted - warmupStarted) +
            ",\"ready\":" + (warmupReady ? "true" : "false"));
  if (!warmupReady) return 3;
  Trace(trace, sequence, "arm_client_ready", "\"warmup_request_data\":false");

  const auto triggerDeadline = std::chrono::steady_clock::now() + kTriggerTimeout;
  std::ifstream trigger;
  while (std::chrono::steady_clock::now() < triggerDeadline) {
    trigger.open(triggerPath);
    if (trigger.good()) break;
    trigger.clear();
    std::this_thread::sleep_for(std::chrono::milliseconds(1));
  }
  if (!trigger.good()) {
    Trace(trace, sequence, "arm_trigger_timeout", "\"single_use\":true");
    return 4;
  }
  std::string token;
  std::getline(trigger, token);
  trigger.close();
  if (token != "arm") {
    Trace(trace, sequence, "arm_trigger_rejected", "\"single_use\":true");
    return 4;
  }
  const auto armStarted = MonotonicNs();
  const auto eventId =
      std::string("gazebo-arm-") + std::to_string(::getpid()) + "-" + std::to_string(armStarted);
  Trace(trace, sequence, "arm_request_start",
        "\"event_id\":\"" + eventId + "\",\"request_data\":true");
  request.Clear();
  response.Clear();
  request.set_data(true);
  serviceSuccess = false;
  const bool armExecuted =
      node.Request(service, request, kServiceTimeoutMs, response, serviceSuccess);
  const auto armCompleted = MonotonicNs();
  const bool armAccepted = armExecuted && serviceSuccess && response.data();
  Trace(trace, sequence, "arm_request_result",
        "\"event_id\":\"" + eventId +
            "\",\"request_data\":true,\"request_executed\":" + (armExecuted ? "true" : "false") +
            ",\"service_success\":" + (serviceSuccess ? "true" : "false") + ",\"response_data\":" +
            (response.data() ? "true" : "false") + ",\"started_ns\":" + std::to_string(armStarted) +
            ",\"completed_ns\":" + std::to_string(armCompleted) +
            ",\"latency_ns\":" + std::to_string(armCompleted - armStarted) +
            ",\"accepted\":" + (armAccepted ? "true" : "false") + ",\"retry_count\":0");
  return armAccepted ? 0 : 5;
}

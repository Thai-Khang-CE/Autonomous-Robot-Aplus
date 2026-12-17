// Read-only native service probe. No publisher, arm request or retry is created.
#include <gz/msgs/boolean.pb.h>
#include <sys/syscall.h>
#include <unistd.h>

#include <chrono>
#include <cstdlib>
#include <fstream>
#include <gz/transport/Node.hh>
#include <iostream>
#include <string>

static int64_t MonotonicNs()
{
  return std::chrono::duration_cast<std::chrono::nanoseconds>(
             std::chrono::steady_clock::now().time_since_epoch())
      .count();
}

int main(int argc, char** argv)
{
  const std::string service = argc == 2 ? argv[1] : "/model/robot_aplus/command_watchdog/estop";
  if (argc > 2 || service.empty() || service.front() != '/' ||
      service.find_first_not_of(
          "abcdefghijklmnopqrstuvwxyzABCDEFGHIJKLMNOPQRSTUVWXYZ0123456789_/") !=
          std::string::npos ||
      !std::getenv("GZ_PARTITION") || std::string(std::getenv("GZ_PARTITION")).empty()) {
    std::cerr << "An isolated GZ_PARTITION and valid service name are required\n";
    return 2;
  }
  std::ifstream bootFile("/proc/sys/kernel/random/boot_id");
  std::string boot;
  std::getline(bootFile, boot);
  if (boot.empty()) return 2;
  const auto pid = getpid();
  const auto tid = syscall(SYS_gettid);
  const auto started = MonotonicNs();
  std::cout << std::boolalpha;
  std::cout << "{\"event\":\"probe_start\",\"clock\":\"CLOCK_MONOTONIC\",\"boot_id\":\"" << boot
            << "\",\"pid\":" << pid << ",\"tid\":" << tid << ",\"monotonic_ns\":" << started
            << ",\"service\":\"" << service << "\",\"request_data\":false,\"timeout_ms\":1500}"
            << std::endl;
  gz::transport::Node node;
  gz::msgs::Boolean request, response;
  request.set_data(false);
  bool isServiceSuccessful = false;
  const auto requested = MonotonicNs();
  const bool isRequestExecuted =
      node.Request(service, request, 1500, response, isServiceSuccessful);
  const auto completed = MonotonicNs();
  const bool isReady = isRequestExecuted && isServiceSuccessful && !response.data();
  std::cout << "{\"event\":\"probe_result\",\"clock\":\"CLOCK_MONOTONIC\",\"boot_id\":\"" << boot
            << "\",\"pid\":" << pid << ",\"tid\":" << tid << ",\"started_ns\":" << started
            << ",\"requested_ns\":" << requested << ",\"completed_ns\":" << completed
            << ",\"service\":\"" << service << "\",\"request_data\":false,\"timeout_ms\":1500"
            << ",\"request_executed\":" << isRequestExecuted
            << ",\"service_success\":" << isServiceSuccessful
            << ",\"response_data\":" << response.data()
            << ",\"response_bytes\":" << response.ByteSizeLong() << ",\"ready\":" << isReady << "}"
            << std::endl;
  return isReady ? 0 : 3;
}

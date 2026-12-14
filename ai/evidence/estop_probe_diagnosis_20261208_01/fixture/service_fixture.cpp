#include <gz/transport/Node.hh>
#include <gz/msgs/boolean.pb.h>
#include <chrono>
#include <thread>
#include <iostream>
#include <mutex>
#include <unistd.h>
using Clock = std::chrono::steady_clock;
std::mutex logMutex;
long long ns() { return std::chrono::duration_cast<std::chrono::nanoseconds>(Clock::now().time_since_epoch()).count(); }
bool respond(const char* name, bool value, bool success, const gz::msgs::Boolean& req, gz::msgs::Boolean& rep) {
  rep.set_data(value);
  std::lock_guard<std::mutex> guard(logMutex);
  std::cout << "{\"event\":\"handler\",\"pid\":" << getpid() << ",\"monotonic_ns\":" << ns() << ",\"service\":\"" << name << "\",\"request\":" << req.data() << ",\"response\":" << rep.data() << ",\"service_result\":" << success << "}" << std::endl;
  return success;
}
bool falseResponse(const gz::msgs::Boolean& q, gz::msgs::Boolean& r) { return respond("false",false,true,q,r); }
bool trueResponse(const gz::msgs::Boolean& q, gz::msgs::Boolean& r) { return respond("true",true,true,q,r); }
bool failResponse(const gz::msgs::Boolean& q, gz::msgs::Boolean& r) { return respond("failure",false,false,q,r); }
int main(int argc, char** argv) {
  gz::transport::Node node;
  if (argc > 1) {
    gz::msgs::Boolean req, rep; req.set_data(false); bool result=false;
    auto start=ns(); bool executed=node.Request(argv[1],req,1500,rep,result);
    std::cout << "{\"event\":\"native_result\",\"started_ns\":" << start << ",\"completed_ns\":" << ns() << ",\"executed\":" << executed << ",\"service_result\":" << result << ",\"response\":" << rep.data() << "}" << std::endl;
    return 0;
  }
  if (!node.Advertise("/diagnostic/false",falseResponse) || !node.Advertise("/diagnostic/true",trueResponse) || !node.Advertise("/diagnostic/failure",failResponse)) return 2;
  auto pub=node.Advertise<gz::msgs::Boolean>("/diagnostic/tick");
  std::cout << "{\"event\":\"ready\",\"pid\":" << getpid() << ",\"monotonic_ns\":" << ns() << "}" << std::endl;
  auto end=Clock::now()+std::chrono::seconds(45);
  gz::msgs::Boolean tick; tick.set_data(true);
  while(Clock::now()<end) { pub.Publish(tick); std::this_thread::sleep_for(std::chrono::milliseconds(10)); }
}

// Match TF samples to DDS writer IDs, then to ROS node names in the graph.
#include <algorithm>
#include <array>
#include <chrono>
#include <iostream>
#include <map>
#include <rclcpp/rclcpp.hpp>
#include <set>
#include <string>
#include <tf2_msgs/msg/tf_message.hpp>
#include <thread>

int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<rclcpp::Node>("tf_ownership_probe");
  using Gid = std::array<uint8_t, RMW_GID_STORAGE_SIZE>;
  std::map<std::string, std::set<Gid>> owners;
  auto observe = [&](const tf2_msgs::msg::TFMessage &msg, const rclcpp::MessageInfo &info) {
    Gid key{};
    const auto &gid = info.get_rmw_message_info().publisher_gid;
    std::copy_n(gid.data, key.size(), key.begin());
    for (const auto &tf : msg.transforms) {
      owners[tf.header.frame_id + " -> " + tf.child_frame_id].insert(key);
    }
  };
  auto dynamic = node->create_subscription<tf2_msgs::msg::TFMessage>("/tf", 100, observe);
  auto fixed = node->create_subscription<tf2_msgs::msg::TFMessage>(
      "/tf_static", rclcpp::QoS(10).transient_local(), observe);
  auto end = std::chrono::steady_clock::now() + std::chrono::seconds(5);
  while (std::chrono::steady_clock::now() < end) {
    rclcpp::spin_some(node);
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
  }
  std::map<Gid, std::string> names;
  for (const auto *topic : {"/tf", "/tf_static"}) {
    for (const auto &endpoint : node->get_publishers_info_by_topic(topic)) {
      names[endpoint.endpoint_gid()] = endpoint.node_name();
    }
  }
  bool ok = true;
  for (const auto &[edge, gids] : owners) {
    std::cout << edge;
    for (const auto &gid : gids) std::cout << "  " << names[gid];
    std::cout << std::endl;
    ok &= gids.size() == 1 && !names[*gids.begin()].empty();
  }
  for (const auto *edge : {"map -> odom", "odom -> base_footprint", "base_footprint -> base_link",
                           "base_link -> lidar_link"}) {
    ok &= owners.count(edge) == 1;
  }
  rclcpp::shutdown();
  return ok ? 0 : 1;
}

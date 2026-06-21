#ifndef DUMMY_OBJECT_INJECTOR__DUMMY_OBJECT_INJECTOR_NODE_HPP_
#define DUMMY_OBJECT_INJECTOR__DUMMY_OBJECT_INJECTOR_NODE_HPP_

#include <rclcpp/rclcpp.hpp>

#include <optional>
#include <autoware_map_msgs/msg/map_projector_info.hpp>
#include <autoware_perception_msgs/msg/detected_objects.hpp>
#include <autoware_perception_msgs/msg/detected_object.hpp>
#include <etsi_its_cpm_ts_msgs/msg/collective_perception_message.hpp>

namespace dummy_object_injector
{

class DummyObjectInjector : public rclcpp::Node
{
public:
  explicit DummyObjectInjector(const rclcpp::NodeOptions & options);

private:
  void onCpmMessage(
    const etsi_its_cpm_ts_msgs::msg::CollectivePerceptionMessage::SharedPtr msg);

  std::optional<autoware_perception_msgs::msg::DetectedObject> convertPerceivedObject(
    const etsi_its_cpm_ts_msgs::msg::PerceivedObject & perceived_object,
    double ref_x, double ref_y, double ref_z);

  rclcpp::Publisher<autoware_perception_msgs::msg::DetectedObjects>::SharedPtr pub_;
  rclcpp::Subscription<etsi_its_cpm_ts_msgs::msg::CollectivePerceptionMessage>::SharedPtr
    cpm_subscription_;
  rclcpp::Subscription<autoware_map_msgs::msg::MapProjectorInfo>::SharedPtr
    map_projector_info_sub_;

  std::optional<autoware_map_msgs::msg::MapProjectorInfo> projector_info_;
  int64_t message_count_;
};

}  // namespace dummy_object_injector

#endif  // DUMMY_OBJECT_INJECTOR__DUMMY_OBJECT_INJECTOR_NODE_HPP_

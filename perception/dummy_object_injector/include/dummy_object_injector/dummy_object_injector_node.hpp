#ifndef DUMMY_OBJECT_INJECTOR__DUMMY_OBJECT_INJECTOR_NODE_HPP_
#define DUMMY_OBJECT_INJECTOR__DUMMY_OBJECT_INJECTOR_NODE_HPP_

#include <rclcpp/rclcpp.hpp>
#include <autoware_perception_msgs/msg/detected_objects.hpp>

namespace dummy_object_injector
{

class DummyObjectInjector : public rclcpp::Node
{
public:
  explicit DummyObjectInjector(const rclcpp::NodeOptions & options);

private:
  void onTimer();

  rclcpp::Publisher<autoware_perception_msgs::msg::DetectedObjects>::SharedPtr pub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace dummy_object_injector

#endif  // DUMMY_OBJECT_INJECTOR__DUMMY_OBJECT_INJECTOR_NODE_HPP_

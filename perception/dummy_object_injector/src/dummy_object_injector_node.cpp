#include "dummy_object_injector/dummy_object_injector_node.hpp"

namespace dummy_object_injector
{

DummyObjectInjector::DummyObjectInjector(const rclcpp::NodeOptions & options)
: Node("dummy_object_injector", options)
{
  pub_ = create_publisher<autoware_perception_msgs::msg::DetectedObjects>(
    "~/output", rclcpp::QoS(1));
  timer_ = create_wall_timer(
    std::chrono::milliseconds(100),
    std::bind(&DummyObjectInjector::onTimer, this));
}

void DummyObjectInjector::onTimer()
{
  autoware_perception_msgs::msg::DetectedObjects output;
  output.header.frame_id = "map";
  output.header.stamp = now();

  autoware_perception_msgs::msg::DetectedObject obj;

  obj.kinematics.pose_with_covariance.pose.position.x = 3786.5321502619836;
  obj.kinematics.pose_with_covariance.pose.position.y = 73801.82902405396;
  obj.kinematics.pose_with_covariance.pose.position.z = 19.70637253503027;
  obj.kinematics.pose_with_covariance.pose.orientation.x = 0.0;
  obj.kinematics.pose_with_covariance.pose.orientation.y = 0.0;
  obj.kinematics.pose_with_covariance.pose.orientation.z = 0.1846145939819627;
  obj.kinematics.pose_with_covariance.pose.orientation.w = 0.9828109948962085;

  obj.kinematics.pose_with_covariance.covariance[0] = 0.1;
  obj.kinematics.pose_with_covariance.covariance[7] = 0.1;
  obj.kinematics.pose_with_covariance.covariance[14] = 0.1;
  obj.kinematics.pose_with_covariance.covariance[21] = 0.01;
  obj.kinematics.pose_with_covariance.covariance[28] = 0.01;
  obj.kinematics.pose_with_covariance.covariance[35] = 0.01;
  obj.kinematics.has_position_covariance = true;
  obj.kinematics.orientation_availability =
    autoware_perception_msgs::msg::DetectedObjectKinematics::AVAILABLE;
  obj.kinematics.has_twist = false;
  obj.kinematics.has_twist_covariance = false;

  obj.shape.type = autoware_perception_msgs::msg::Shape::BOUNDING_BOX;
  obj.shape.dimensions.x = 4.14;
  obj.shape.dimensions.y = 1.85;
  obj.shape.dimensions.z = 1.17;

  obj.existence_probability = 1.0;

  obj.classification.resize(1);
  obj.classification[0].label =
    autoware_perception_msgs::msg::ObjectClassification::CAR;
  obj.classification[0].probability = 1.0;

  output.objects.push_back(obj);
  pub_->publish(output);
}

}  // namespace dummy_object_injector

#include <rclcpp_components/register_node_macro.hpp>
RCLCPP_COMPONENTS_REGISTER_NODE(dummy_object_injector::DummyObjectInjector)

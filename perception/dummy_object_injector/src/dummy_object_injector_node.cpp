#include "dummy_object_injector/dummy_object_injector_node.hpp"

#include <cmath>
#include <memory>
#include <sstream>
#include <string>

namespace dummy_object_injector
{

DummyObjectInjector::DummyObjectInjector(const rclcpp::NodeOptions & options)
: Node("dummy_object_injector", options), message_count_(0)
{
  pub_ = create_publisher<autoware_perception_msgs::msg::DetectedObjects>(
    "~/output", rclcpp::QoS(1));

  cpm_subscription_ = create_subscription<etsi_its_cpm_ts_msgs::msg::CollectivePerceptionMessage>(
    "/vehicle_7303/CPM", rclcpp::QoS(10),
    std::bind(&DummyObjectInjector::onCpmMessage, this, std::placeholders::_1));

  RCLCPP_INFO(get_logger(), "DummyObjectInjector started - listening on /vehicle_7303/CPM");
}

void DummyObjectInjector::onCpmMessage(
  const etsi_its_cpm_ts_msgs::msg::CollectivePerceptionMessage::SharedPtr msg)
{
  message_count_++;

  autoware_perception_msgs::msg::DetectedObjects output;
  output.header.frame_id = "map";
  output.header.stamp = now();

  std::vector<std::string> object_summaries;

  if (msg->payload.cpm_containers.value.array.empty()) {
    RCLCPP_INFO(get_logger(), "CPM #%ld -> no cpm_containers", message_count_);
  } else {
    for (const auto & wrapped : msg->payload.cpm_containers.value.array) {
      if (wrapped.container_id.value == wrapped.CHOICE_CONTAINER_DATA_PERCEIVED_OBJECT_CONTAINER) {
        const auto & poc = wrapped.container_data_perceived_object_container;
        for (const auto & perceived : poc.perceived_objects.array) {
          try {
            autoware_perception_msgs::msg::DetectedObject obj = convertPerceivedObject(perceived);
            std::stringstream ss;
            int id = 0;
            if (perceived.object_id_is_present) {
              id = perceived.object_id.value;
            }
            ss << "id=" << id << " pos=(" << obj.kinematics.pose_with_covariance.pose.position.x
               << ", " << obj.kinematics.pose_with_covariance.pose.position.y << ")m";
            object_summaries.push_back(ss.str());
            output.objects.push_back(obj);
          } catch (const std::exception & e) {
            RCLCPP_WARN(get_logger(), "Failed to convert perceived object: %s", e.what());
          }
        }
      }
    }

    if (object_summaries.empty()) {
      RCLCPP_INFO(get_logger(), "CPM #%ld -> no perceived objects", message_count_);
    } else {
      std::stringstream ss;
      for (size_t i = 0; i < object_summaries.size(); ++i) {
        if (i > 0) ss << " | ";
        ss << object_summaries[i];
      }
      RCLCPP_INFO(
        get_logger(), "CPM #%ld -> %zu object(s): %s", message_count_, output.objects.size(),
        ss.str().c_str());
    }

    pub_->publish(output);
  }
}

autoware_perception_msgs::msg::DetectedObject DummyObjectInjector::convertPerceivedObject(
  const etsi_its_cpm_ts_msgs::msg::PerceivedObject & perceived)
{
  autoware_perception_msgs::msg::DetectedObject obj;
  obj.existence_probability = 1.0;

  obj.classification.resize(1);
  obj.classification[0].label = autoware_perception_msgs::msg::ObjectClassification::UNKNOWN;
  obj.classification[0].probability = 1.0;

  obj.kinematics.pose_with_covariance.pose.orientation.x = 0.0;
  obj.kinematics.pose_with_covariance.pose.orientation.y = 0.0;
  obj.kinematics.pose_with_covariance.pose.orientation.z = 0.0;
  obj.kinematics.pose_with_covariance.pose.orientation.w = 1.0;

  obj.kinematics.has_position_covariance = false;
  obj.kinematics.orientation_availability =
    autoware_perception_msgs::msg::DetectedObjectKinematics::UNAVAILABLE;
  obj.kinematics.has_twist = false;
  obj.kinematics.has_twist_covariance = false;

  obj.shape.type = autoware_perception_msgs::msg::Shape::BOUNDING_BOX;
  obj.shape.dimensions.x = 0.0;
  obj.shape.dimensions.y = 0.0;
  obj.shape.dimensions.z = 0.0;

  try {
    if (perceived.position.x_coordinate.value.value != 0) {
      double x_m = static_cast<double>(perceived.position.x_coordinate.value.value) / 100.0;
      obj.kinematics.pose_with_covariance.pose.position.x = x_m;
    }
    if (perceived.position.y_coordinate.value.value != 0) {
      double y_m = static_cast<double>(perceived.position.y_coordinate.value.value) / 100.0;
      obj.kinematics.pose_with_covariance.pose.position.y = y_m;
    }
    // z coordinate optional
    if (perceived.position.z_coordinate_is_present) {
      obj.kinematics.pose_with_covariance.pose.position.z =
        static_cast<double>(perceived.position.z_coordinate.value.value) / 100.0;
    }
  } catch (...) {
    // keep defaults (0.0)
  }

  if (perceived.velocity_is_present &&
    perceived.velocity.choice == perceived.velocity.CHOICE_CARTESIAN_VELOCITY)
  {
    const auto & vel = perceived.velocity.cartesian_velocity;
    double vx = static_cast<double>(vel.x_velocity.value.value) / 100.0;
    double vy = static_cast<double>(vel.y_velocity.value.value) / 100.0;
    obj.kinematics.has_twist = true;
    obj.kinematics.twist_with_covariance.twist.linear.x = vx;
    obj.kinematics.twist_with_covariance.twist.linear.y = vy;

    // infer heading from motion direction
    if (std::hypot(vx, vy) > 1e-3) {
      const double yaw = std::atan2(vy, vx);
      obj.kinematics.pose_with_covariance.pose.orientation.z = std::sin(yaw * 0.5);
      obj.kinematics.pose_with_covariance.pose.orientation.w = std::cos(yaw * 0.5);
      obj.kinematics.orientation_availability =
        autoware_perception_msgs::msg::DetectedObjectKinematics::AVAILABLE;
    }
  }

  if (perceived.object_dimension_x_is_present) {
    obj.shape.dimensions.x = static_cast<double>(perceived.object_dimension_x.value.value) / 100.0;
  }
  if (perceived.object_dimension_y_is_present) {
    obj.shape.dimensions.y = static_cast<double>(perceived.object_dimension_y.value.value) / 100.0;
  }
  if (perceived.object_dimension_z_is_present) {
    obj.shape.dimensions.z = static_cast<double>(perceived.object_dimension_z.value.value) / 100.0;
  }

  return obj;
}

}  // namespace dummy_object_injector

#include <rclcpp_components/register_node_macro.hpp>
RCLCPP_COMPONENTS_REGISTER_NODE(dummy_object_injector::DummyObjectInjector)

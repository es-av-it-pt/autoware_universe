#include "dummy_object_injector/dummy_object_injector_node.hpp"

#include <autoware/geography_utils/height.hpp>
#include <autoware/geography_utils/projection.hpp>
#include <geographic_msgs/msg/geo_point.hpp>
#include <geometry_msgs/msg/point.hpp>

#include <cmath>
#include <cstdint>
#include <sstream>
#include <string>
#include <vector>

#include <optional>

namespace dummy_object_injector
{

namespace
{
constexpr int CpmProtocolVersion = 2;
constexpr int CartesianLargeNegativeOutOfRange = -131072;
constexpr int CartesianLargePositiveOutOfRange = 131071;
constexpr int VelocityNegativeOutOfRange = -16383;
constexpr int VelocityPositiveOutOfRange = 16382;
constexpr int VelocityUnavailable = 16383;
constexpr int ObjectDimensionOutOfRange = 255;
constexpr int ObjectDimensionUnavailable = 256;
constexpr int AltitudeNegativeOutOfRange = -100000;
constexpr int AltitudePositiveOutOfRange = 800000;
constexpr int AltitudeUnavailable = 800001;
constexpr double AltitudeMinMeters = -1000.0;
constexpr double AltitudeMaxMeters = 7999.99;
constexpr int LatMin = -900000000;
constexpr int LatMax = 900000000;
constexpr int LonMin = -1800000000;
constexpr int LonMax = 1800000000;
constexpr int DeltaTimeMin = -2048;
constexpr int DeltaTimeMax = 2047;

constexpr int64_t LeapSecondsSince2004Ms = 5000;
constexpr int64_t UnixMs2004 = 1072915200000;

rclcpp::Time itsTimestampToRosTime(const int64_t its_timestamp_ms)
{
  const int64_t unix_ns = (its_timestamp_ms - LeapSecondsSince2004Ms + UnixMs2004) * 1000000LL;
  return rclcpp::Time(unix_ns, RCL_ROS_TIME);
}

bool isValidCartesianCoordinate(const int value)
{
  return value > CartesianLargeNegativeOutOfRange && value < CartesianLargePositiveOutOfRange;
}

bool isValidVelocityComponent(const int value)
{
  return value > VelocityNegativeOutOfRange && value < VelocityPositiveOutOfRange &&
    value != VelocityUnavailable;
}

bool isValidObjectDimension(const int value)
{
  return value > 0 && value < ObjectDimensionOutOfRange && value != ObjectDimensionUnavailable;
}
}  // namespace

DummyObjectInjector::DummyObjectInjector(const rclcpp::NodeOptions & options)
: Node("dummy_object_injector", options), message_count_(0)
{
  pub_ = create_publisher<autoware_perception_msgs::msg::DetectedObjects>(
    "~/output", rclcpp::QoS(1));

  cpm_subscription_ = create_subscription<etsi_its_cpm_ts_msgs::msg::CollectivePerceptionMessage>(
    "~/input/cpm", rclcpp::QoS(10),
    std::bind(&DummyObjectInjector::onCpmMessage, this, std::placeholders::_1));

  map_projector_info_sub_ = create_subscription<autoware_map_msgs::msg::MapProjectorInfo>(
    "/map/map_projector_info",
    rclcpp::QoS(1).reliable().transient_local(),
    [this](const autoware_map_msgs::msg::MapProjectorInfo::SharedPtr msg) {
      projector_info_ = *msg;
    });

  RCLCPP_INFO(get_logger(), "DummyObjectInjector started - listening on ~/input/cpm");
}

void DummyObjectInjector::onCpmMessage(
  const etsi_its_cpm_ts_msgs::msg::CollectivePerceptionMessage::SharedPtr msg)
{
  message_count_++;

  const auto & its_header = msg->header;
  if (its_header.message_id.value != its_header.message_id.CPM) {
    RCLCPP_WARN_THROTTLE(
      get_logger(), *get_clock(), 5000,
      "Received message with non-CPM messageId (%d); dropping", its_header.message_id.value);
    return;
  }
  if (its_header.protocol_version.value != CpmProtocolVersion) {
    RCLCPP_WARN_THROTTLE(
      get_logger(), *get_clock(), 5000,
      "Unsupported CPM protocolVersion %d (expected %d); dropping",
      its_header.protocol_version.value, CpmProtocolVersion);
    return;
  }
  const uint32_t station_id = its_header.station_id.value;

  if (!projector_info_) {
    RCLCPP_WARN_THROTTLE(
      get_logger(), *get_clock(), 5000, "map_projector_info not yet received; dropping CPM");
    return;
  }

  using MapProjectorInfo = autoware_map_msgs::msg::MapProjectorInfo;
  if (projector_info_->projector_type == MapProjectorInfo::LOCAL) {
    RCLCPP_WARN_THROTTLE(
      get_logger(), *get_clock(), 5000,
      "Map uses LOCAL projection with no geographic reference; cannot convert CPM WGS84 position");
    return;
  }

  const auto & ref_pos = msg->payload.management_container.reference_position;
  if (ref_pos.latitude.value < LatMin || ref_pos.latitude.value > LatMax ||
      ref_pos.longitude.value <= LonMin || ref_pos.longitude.value > LonMax) {
    RCLCPP_WARN(
      get_logger(), "CPM reference position out of valid range (lat=%d lon=%d); dropping",
      ref_pos.latitude.value, ref_pos.longitude.value);
    return;
  }

  geographic_msgs::msg::GeoPoint gps;
  gps.latitude = static_cast<double>(ref_pos.latitude.value) * 1e-7;
  gps.longitude = static_cast<double>(ref_pos.longitude.value) * 1e-7;
  const int alt_raw = ref_pos.altitude.altitude_value.value;
  if (alt_raw == AltitudeUnavailable) {
    RCLCPP_WARN_THROTTLE(
      get_logger(), *get_clock(), 5000, "CPM reference altitude unavailable; z will be unreliable");
    gps.altitude = 0.0;
  } else if (alt_raw == AltitudeNegativeOutOfRange) {
    RCLCPP_WARN_THROTTLE(
      get_logger(), *get_clock(), 5000,
      "CPM reference altitude below valid range (<= -1000 m); clamping z");
    gps.altitude = AltitudeMinMeters;
  } else if (alt_raw == AltitudePositiveOutOfRange) {
    RCLCPP_WARN_THROTTLE(
      get_logger(), *get_clock(), 5000,
      "CPM reference altitude above valid range (> 7999.99 m); clamping z");
    gps.altitude = AltitudeMaxMeters;
  } else {
    gps.altitude = static_cast<double>(alt_raw) * 0.01;
  }

  const geometry_msgs::msg::Point ref_pt =
    autoware::geography_utils::project_forward(gps, *projector_info_);
  const double ref_x = ref_pt.x;
  const double ref_y = ref_pt.y;
  const double ref_z = autoware::geography_utils::convert_height(
    ref_pt.z, gps.latitude, gps.longitude,
    MapProjectorInfo::WGS84, projector_info_->vertical_datum);

  const int64_t reference_time_its =
    static_cast<int64_t>(msg->payload.management_container.reference_time.value);

  autoware_perception_msgs::msg::DetectedObjects output;
  output.header.frame_id = "map";
  output.header.stamp = itsTimestampToRosTime(reference_time_its);

  std::vector<std::string> object_summaries;

  for (const auto & wrapped : msg->payload.cpm_containers.value.array) {
    if (wrapped.container_id.value != wrapped.CHOICE_CONTAINER_DATA_PERCEIVED_OBJECT_CONTAINER) {
      continue;
    }
    const auto & poc = wrapped.container_data_perceived_object_container;
    for (const auto & perceived : poc.perceived_objects.array) {
      std::optional<autoware_perception_msgs::msg::DetectedObject> obj =
        convertPerceivedObject(perceived, ref_x, ref_y, ref_z);
      if (!obj) {
        continue;
      }

      int delta_ms = 0;
      const int delta_raw = perceived.measurement_delta_time.value;
      if (delta_raw < DeltaTimeMin || delta_raw > DeltaTimeMax) {
        RCLCPP_WARN(
          get_logger(), "PerceivedObject measurementDeltaTime out of range (%d); using 0", delta_raw);
      } else {
        delta_ms = delta_raw;
      }

      if (obj->kinematics.has_twist) {
        const double delta_s = static_cast<double>(delta_ms) / 1000.0;
        obj->kinematics.pose_with_covariance.pose.position.x -=
          obj->kinematics.twist_with_covariance.twist.linear.x * delta_s;
        obj->kinematics.pose_with_covariance.pose.position.y -=
          obj->kinematics.twist_with_covariance.twist.linear.y * delta_s;
      }

      int id = 0;
      if (perceived.object_id_is_present) {
        id = perceived.object_id.value;
      }
      std::stringstream ss;
      ss << "id=" << id << " dt=" << delta_ms << "ms pos=("
         << obj->kinematics.pose_with_covariance.pose.position.x << ", "
         << obj->kinematics.pose_with_covariance.pose.position.y << ")m";
      object_summaries.push_back(ss.str());

      output.objects.push_back(*obj);
    }
  }

  if (object_summaries.empty()) {
    RCLCPP_INFO(
      get_logger(), "CPM #%ld from station %u -> no perceived objects",
      static_cast<long>(message_count_), station_id);
  } else {
    std::stringstream ss;
    for (size_t i = 0; i < object_summaries.size(); ++i) {
      if (i > 0) ss << " | ";
      ss << object_summaries[i];
    }
    RCLCPP_INFO(
      get_logger(), "CPM #%ld from station %u -> %zu object(s): %s",
      static_cast<long>(message_count_), station_id, output.objects.size(), ss.str().c_str());
  }

  pub_->publish(output);
}

std::optional<autoware_perception_msgs::msg::DetectedObject> DummyObjectInjector::convertPerceivedObject(
  const etsi_its_cpm_ts_msgs::msg::PerceivedObject & perceived,
  double ref_x, double ref_y, double ref_z)
{
  if (!perceived.object_id_is_present) {
    RCLCPP_WARN(get_logger(), "PerceivedObject missing objectId; skipping");
    return std::nullopt;
  }

  const int x_raw = perceived.position.x_coordinate.value.value;
  const int y_raw = perceived.position.y_coordinate.value.value;
  if (!isValidCartesianCoordinate(x_raw) || !isValidCartesianCoordinate(y_raw)) {
    RCLCPP_WARN(get_logger(), "PerceivedObject has out-of-range x/y; skipping");
    return std::nullopt;
  }

  autoware_perception_msgs::msg::DetectedObject obj;
  obj.existence_probability = 1.0;

  obj.classification.resize(1);
  obj.classification[0].probability = 1.0f;

  if (perceived.classification_is_present && !perceived.classification.array.empty()) {
    const auto & cls = perceived.classification.array[0];
    const auto & oc = cls.object_class;
    using Label = autoware_perception_msgs::msg::ObjectClassification;

    if (oc.choice == oc.CHOICE_VEHICLE_SUB_CLASS) {
      const auto v = oc.vehicle_sub_class.value;
      if (v == oc.vehicle_sub_class.PASSENGER_CAR) {
        obj.classification[0].label = Label::CAR;
      } else if (v == oc.vehicle_sub_class.BUS) {
        obj.classification[0].label = Label::BUS;
      } else if (
        v == oc.vehicle_sub_class.LIGHT_TRUCK || v == oc.vehicle_sub_class.HEAVY_TRUCK ||
        v == oc.vehicle_sub_class.SPECIAL_VEHICLE || v == oc.vehicle_sub_class.AGRICULTURAL) {
        obj.classification[0].label = Label::TRUCK;
      } else if (v == oc.vehicle_sub_class.TRAILER) {
        obj.classification[0].label = Label::TRAILER;
      } else {
        obj.classification[0].label = Label::CAR;  // assume car if unknown
      }
    } else if (oc.choice == oc.CHOICE_VRU_SUB_CLASS) {
      const auto vru = oc.vru_sub_class.choice;
      if (vru == oc.vru_sub_class.CHOICE_PEDESTRIAN) {
        obj.classification[0].label = Label::PEDESTRIAN;
      } else if (vru == oc.vru_sub_class.CHOICE_BICYCLIST_AND_LIGHT_VRU_VEHICLE) {
        obj.classification[0].label = Label::BICYCLE;
      } else if (vru == oc.vru_sub_class.CHOICE_MOTORCYCLIST) {
        obj.classification[0].label = Label::MOTORCYCLE;
      } else {
        obj.classification[0].label = Label::UNKNOWN;
      }
    } else {
      obj.classification[0].label = Label::UNKNOWN;
    }

    if (cls.confidence.value != cls.confidence.UNAVAILABLE) {
      obj.classification[0].probability = cls.confidence.value / 100.0f;
    }
  } else {
    obj.classification[0].label = autoware_perception_msgs::msg::ObjectClassification::CAR;
  }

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

  obj.kinematics.pose_with_covariance.pose.position.x = ref_x + static_cast<double>(x_raw) / 100.0;
  obj.kinematics.pose_with_covariance.pose.position.y = ref_y + static_cast<double>(y_raw) / 100.0;
  obj.kinematics.pose_with_covariance.pose.position.z = ref_z;
  if (perceived.position.z_coordinate_is_present) {
    const int z_raw = perceived.position.z_coordinate.value.value;
    if (isValidCartesianCoordinate(z_raw)) {
      obj.kinematics.pose_with_covariance.pose.position.z = ref_z + static_cast<double>(z_raw) / 100.0;
    } else {
      RCLCPP_WARN(get_logger(), "PerceivedObject has out-of-range z; omitting z coordinate");
    }
  }

  if (perceived.velocity_is_present &&
    perceived.velocity.choice == perceived.velocity.CHOICE_CARTESIAN_VELOCITY)
  {
    const auto & vel = perceived.velocity.cartesian_velocity;
    const int vx_raw = vel.x_velocity.value.value;
    const int vy_raw = vel.y_velocity.value.value;
    if (isValidVelocityComponent(vx_raw) && isValidVelocityComponent(vy_raw)) {
      const double vx = static_cast<double>(vx_raw) / 100.0;
      const double vy = static_cast<double>(vy_raw) / 100.0;
      obj.kinematics.has_twist = true;
      obj.kinematics.twist_with_covariance.twist.linear.x = vx;
      obj.kinematics.twist_with_covariance.twist.linear.y = vy;

      if (std::hypot(vx, vy) > 1e-3) {
        const double yaw = std::atan2(vy, vx);
        obj.kinematics.pose_with_covariance.pose.orientation.z = std::sin(yaw * 0.5);
        obj.kinematics.pose_with_covariance.pose.orientation.w = std::cos(yaw * 0.5);
        obj.kinematics.orientation_availability =
          autoware_perception_msgs::msg::DetectedObjectKinematics::AVAILABLE;
      }
    } else {
      RCLCPP_WARN(get_logger(), "PerceivedObject has out-of-range velocity; omitting twist");
    }
  } else if (perceived.velocity_is_present) {
    RCLCPP_WARN_THROTTLE(
      get_logger(), *get_clock(), 5000,
      "PerceivedObject uses polar velocity format which is not yet supported; omitting twist");
  }

  if (perceived.object_dimension_x_is_present) {
    const int dim_raw = perceived.object_dimension_x.value.value;
    if (isValidObjectDimension(dim_raw)) {
      obj.shape.dimensions.x = static_cast<double>(dim_raw) / 10.0;
    }
  }
  if (perceived.object_dimension_y_is_present) {
    const int dim_raw = perceived.object_dimension_y.value.value;
    if (isValidObjectDimension(dim_raw)) {
      obj.shape.dimensions.y = static_cast<double>(dim_raw) / 10.0;
    }
  }
  if (perceived.object_dimension_z_is_present) {
    const int dim_raw = perceived.object_dimension_z.value.value;
    if (isValidObjectDimension(dim_raw)) {
      obj.shape.dimensions.z = static_cast<double>(dim_raw) / 10.0;
    }
  }

  return obj;
}

}  // namespace dummy_object_injector

#include <rclcpp_components/register_node_macro.hpp>
RCLCPP_COMPONENTS_REGISTER_NODE(dummy_object_injector::DummyObjectInjector)

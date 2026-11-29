#include <memory>
#include <string>
#include <utility>

#include <rclcpp/rclcpp.hpp>
#include <livox_pointcloud_bridge/conversion.hpp>

class CustomToPointCloud2 : public rclcpp::Node {
public:
  CustomToPointCloud2() : Node("livox_custom_to_pointcloud2") {
    const auto input_topic = declare_parameter<std::string>("input_topic", "/livox/lidar");
    const auto output_topic = declare_parameter<std::string>("output_topic", "/livox/points");
    if (input_topic.empty() || output_topic.empty() || input_topic == output_topic) {
      throw std::invalid_argument("input_topic and output_topic must be nonempty and different");
    }
    publisher_ = create_publisher<sensor_msgs::msg::PointCloud2>(
      output_topic, rclcpp::QoS(10).reliable());
    subscription_ = create_subscription<livox_ros_driver2::msg::CustomMsg>(
      input_topic, rclcpp::SensorDataQoS().keep_last(10),
      [this](livox_ros_driver2::msg::CustomMsg::ConstSharedPtr input) {
        try {
          publisher_->publish(livox_pointcloud_bridge::convert(*input));
        } catch (const std::invalid_argument& error) {
          RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
            "Dropping malformed CustomMsg: %s", error.what());
        } catch (const std::length_error& error) {
          RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
            "Dropping oversized CustomMsg: %s", error.what());
        }
      });
    RCLCPP_INFO(get_logger(), "%s (CustomMsg) -> %s (PointCloud2); preserving header and point offsets",
      input_topic.c_str(), output_topic.c_str());
  }

private:
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr publisher_;
  rclcpp::Subscription<livox_ros_driver2::msg::CustomMsg>::SharedPtr subscription_;
};

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<CustomToPointCloud2>());
  rclcpp::shutdown();
  return 0;
}

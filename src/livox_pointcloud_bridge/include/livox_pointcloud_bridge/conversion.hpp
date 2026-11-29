#pragma once

#include <cmath>
#include <cstdint>
#include <cstring>
#include <limits>
#include <stdexcept>

#include <livox_ros_driver2/msg/custom_msg.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/msg/point_field.hpp>

namespace livox_pointcloud_bridge {

inline sensor_msgs::msg::PointCloud2 convert(const livox_ros_driver2::msg::CustomMsg& input) {
  constexpr std::uint32_t point_step = 24;
  if (input.point_num != input.points.size()) {
    throw std::invalid_argument("point_num differs from the length of points");
  }
  if (input.points.size() > std::numeric_limits<std::uint32_t>::max() / point_step) {
    throw std::length_error("point cloud is too large for PointCloud2 row_step");
  }

  using Field = sensor_msgs::msg::PointField;
  auto field = [](const char* name, std::uint32_t offset, std::uint8_t type) {
    Field value;
    value.name = name;
    value.offset = offset;
    value.datatype = type;
    value.count = 1;
    return value;
  };

  sensor_msgs::msg::PointCloud2 output;
  output.header = input.header;
  output.height = 1;
  output.width = static_cast<std::uint32_t>(input.points.size());
  output.fields = {
    field("x", 0, Field::FLOAT32),
    field("y", 4, Field::FLOAT32),
    field("z", 8, Field::FLOAT32),
    field("intensity", 12, Field::FLOAT32),
    // Koide interprets UINT32 "t" as a per-point offset in nanoseconds.
    field("t", 16, Field::UINT32),
    field("tag", 20, Field::UINT8),
    field("line", 21, Field::UINT8),
  };
  const std::uint16_t endian_probe = 1;
  output.is_bigendian = *reinterpret_cast<const std::uint8_t*>(&endian_probe) != 1;
  output.point_step = point_step;
  output.row_step = point_step * output.width;
  output.data.resize(output.row_step, 0);
  output.is_dense = true;

  for (std::size_t i = 0; i < input.points.size(); ++i) {
    const auto& point = input.points[i];
    auto* data = output.data.data() + i * point_step;
    const float intensity = static_cast<float>(point.reflectivity);
    std::memcpy(data + 0, &point.x, sizeof(float));
    std::memcpy(data + 4, &point.y, sizeof(float));
    std::memcpy(data + 8, &point.z, sizeof(float));
    std::memcpy(data + 12, &intensity, sizeof(float));
    std::memcpy(data + 16, &point.offset_time, sizeof(std::uint32_t));
    data[20] = point.tag;
    data[21] = point.line;
    output.is_dense = output.is_dense && std::isfinite(point.x) &&
      std::isfinite(point.y) && std::isfinite(point.z);
  }
  return output;
}

}  // namespace livox_pointcloud_bridge

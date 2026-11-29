#include <gtest/gtest.h>
#include <limits>
#include <sensor_msgs/point_cloud2_iterator.hpp>
#include <livox_pointcloud_bridge/conversion.hpp>

namespace {

livox_ros_driver2::msg::CustomMsg sample() {
  livox_ros_driver2::msg::CustomMsg input;
  input.header.frame_id = "livox_frame";
  input.header.stamp.sec = 1795000000;
  input.header.stamp.nanosec = 123456789;
  input.timebase = 1795000000123456789ULL;
  input.point_num = 2;
  input.points.resize(2);
  input.points[0].x = 1.25F;
  input.points[0].y = -2.5F;
  input.points[0].z = 3.75F;
  input.points[0].reflectivity = 255;
  input.points[0].offset_time = 16777217U;
  input.points[0].tag = 0x10;
  input.points[0].line = 3;
  input.points[1].x = -4.0F;
  input.points[1].reflectivity = 7;
  input.points[1].offset_time = 99999999U;
  return input;
}

TEST(Conversion, PreservesCoordinatesHeaderAndReflectivity) {
  const auto input = sample();
  const auto output = livox_pointcloud_bridge::convert(input);
  EXPECT_EQ(output.header, input.header);
  EXPECT_EQ(output.width, 2U);
  EXPECT_EQ(output.height, 1U);
  EXPECT_EQ(output.data.size(), output.row_step);
  EXPECT_EQ(output.row_step, output.width * output.point_step);
  EXPECT_TRUE(output.is_dense);
  sensor_msgs::PointCloud2ConstIterator<float> x(output, "x");
  sensor_msgs::PointCloud2ConstIterator<float> y(output, "y");
  sensor_msgs::PointCloud2ConstIterator<float> z(output, "z");
  sensor_msgs::PointCloud2ConstIterator<float> intensity(output, "intensity");
  EXPECT_FLOAT_EQ(*x, 1.25F);
  EXPECT_FLOAT_EQ(*y, -2.5F);
  EXPECT_FLOAT_EQ(*z, 3.75F);
  EXPECT_FLOAT_EQ(*intensity, 255.0F);
  ++x;
  ++intensity;
  EXPECT_FLOAT_EQ(*x, -4.0F);
  EXPECT_FLOAT_EQ(*intensity, 7.0F);
}

TEST(Conversion, PreservesNanosecondOffsetsAndLivoxMetadata) {
  const auto output = livox_pointcloud_bridge::convert(sample());
  sensor_msgs::PointCloud2ConstIterator<std::uint32_t> t(output, "t");
  sensor_msgs::PointCloud2ConstIterator<std::uint8_t> tag(output, "tag");
  sensor_msgs::PointCloud2ConstIterator<std::uint8_t> line(output, "line");
  EXPECT_EQ(*t, 16777217U);
  EXPECT_EQ(*tag, 0x10);
  EXPECT_EQ(*line, 3);
  ++t;
  EXPECT_EQ(*t, 99999999U);
}

TEST(Conversion, KeepsNonfinitePointsAndMarksCloudAsNotDense) {
  auto input = sample();
  input.points[1].z = std::numeric_limits<float>::quiet_NaN();
  const auto output = livox_pointcloud_bridge::convert(input);
  EXPECT_EQ(output.width, input.point_num);
  EXPECT_FALSE(output.is_dense);
  sensor_msgs::PointCloud2ConstIterator<float> z(output, "z");
  ++z;
  EXPECT_TRUE(std::isnan(*z));
}

TEST(Conversion, HandlesAnEmptyScanWithoutInventingPoints) {
  livox_ros_driver2::msg::CustomMsg input;
  input.header.frame_id = "livox_frame";
  const auto output = livox_pointcloud_bridge::convert(input);
  EXPECT_EQ(output.header, input.header);
  EXPECT_EQ(output.width, 0U);
  EXPECT_TRUE(output.data.empty());
}

TEST(Conversion, RejectsAnInconsistentPointCount) {
  auto input = sample();
  input.point_num = 1;
  EXPECT_THROW(livox_pointcloud_bridge::convert(input), std::invalid_argument);
}

}  // namespace

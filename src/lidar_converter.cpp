#include "sensor_pipeline/lidar_converter.hpp"

#include <exception>
#include <utility>

#include <sensor_msgs/point_cloud2_iterator.hpp>

namespace sensor_pipeline
{

bool LidarConverter::has_intensity_field(const sensor_msgs::msg::PointCloud2 & msg) const
{
  for (const auto & field : msg.fields) {
    if (field.name == "intensity") {
      return true;
    }
  }
  return false;
}

SensorFramePtr LidarConverter::convert(
  const sensor_msgs::msg::PointCloud2::ConstSharedPtr & msg)
{
  if (!msg || msg->width == 0 || msg->height == 0) {
    mark_failed();
    return nullptr;
  }

  const bool has_intensity = has_intensity_field(*msg);
  const uint8_t fields_per_point = has_intensity ? 4 : 3;
  const uint32_t point_count = msg->width * msg->height;

  auto frame = make_frame(
    SensorType::LIDAR,
    to_timestamp_ns(msg->header.stamp.sec, msg->header.stamp.nanosec),
    msg->header.frame_id);

  LidarData data;
  data.point_count = point_count;
  data.fields_per_point = fields_per_point;
  data.points.reserve(static_cast<size_t>(point_count) * fields_per_point);

  try {
    sensor_msgs::PointCloud2ConstIterator<float> it_x(*msg, "x");
    sensor_msgs::PointCloud2ConstIterator<float> it_y(*msg, "y");
    sensor_msgs::PointCloud2ConstIterator<float> it_z(*msg, "z");

    if (has_intensity) {
      sensor_msgs::PointCloud2ConstIterator<float> it_i(*msg, "intensity");
      for (; it_x != it_x.end(); ++it_x, ++it_y, ++it_z, ++it_i) {
        data.points.push_back(*it_x);
        data.points.push_back(*it_y);
        data.points.push_back(*it_z);
        data.points.push_back(*it_i);
      }
    } else {
      for (; it_x != it_x.end(); ++it_x, ++it_y, ++it_z) {
        data.points.push_back(*it_x);
        data.points.push_back(*it_y);
        data.points.push_back(*it_z);
      }
    }
  } catch (const std::exception & e) {
    // 字段缺失（比如没有 x/y/z）或迭代器构造失败
    mark_failed();
    return nullptr;
  }

  frame->payload = std::move(data);
  return frame;
}

}  // namespace sensor_pipeline

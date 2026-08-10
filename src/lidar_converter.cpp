#include "sensor_pipeline/lidar_converter.hpp"

#include <cmath>
#include <utility>

namespace sensor_pipeline
{

SensorFramePtr LidarConverter::convert(
  const sensor_msgs::msg::LaserScan::ConstSharedPtr & msg)
{
  if (!msg || msg->ranges.empty()) {
    mark_failed();
    return nullptr;
  }

  const bool has_intensity = !msg->intensities.empty() &&
    msg->intensities.size() == msg->ranges.size();
  const uint8_t fields_per_point = has_intensity ? 4 : 3;

  auto frame = make_frame(
    SensorType::LIDAR,
    to_timestamp_ns(msg->header.stamp.sec, msg->header.stamp.nanosec),
    msg->header.frame_id);

  LidarData data;
  data.fields_per_point = fields_per_point;
  data.points.reserve(msg->ranges.size() * fields_per_point);

  uint32_t valid_count = 0;
  for (size_t i = 0; i < msg->ranges.size(); ++i) {
    const float range = msg->ranges[i];

    // 过滤无效测距值：inf 表示超出最大量程，nan 表示无回波，
    // 二者都不是真实障碍物坐标，不能当作有效点传下去。
    if (!std::isfinite(range) || range < msg->range_min || range > msg->range_max) {
      continue;
    }

    const float angle = msg->angle_min + static_cast<float>(i) * msg->angle_increment;
    data.points.push_back(range * std::cos(angle));
    data.points.push_back(range * std::sin(angle));
    data.points.push_back(0.0f);   // 2D 雷达没有高度信息，不伪造 z 值

    if (has_intensity) {
      data.points.push_back(msg->intensities[i]);
    }
    ++valid_count;
  }

  if (valid_count == 0) {
    mark_failed();
    return nullptr;
  }

  data.point_count = valid_count;
  frame->payload = std::move(data);
  return frame;
}

}  // namespace sensor_pipeline

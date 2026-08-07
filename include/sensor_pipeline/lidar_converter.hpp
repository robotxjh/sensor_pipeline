#pragma once

#include <sensor_msgs/msg/point_cloud2.hpp>

#include "sensor_pipeline/converter.hpp"

namespace sensor_pipeline
{

// 将 sensor_msgs::msg::PointCloud2 转换为内部统一的 SensorFrame（LidarData）。
// 使用 sensor_msgs::PointCloud2Iterator 按字段名遍历，不依赖 PCL。
class LidarConverter : public Converter<sensor_msgs::msg::PointCloud2>
{
public:
  using Converter::Converter;

  SensorFramePtr convert(
    const sensor_msgs::msg::PointCloud2::ConstSharedPtr & msg) override;

private:
  bool has_intensity_field(const sensor_msgs::msg::PointCloud2 & msg) const;
};

}  // namespace sensor_pipeline

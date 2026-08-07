#pragma once

#include <sensor_msgs/msg/imu.hpp>

#include "sensor_pipeline/converter.hpp"

namespace sensor_pipeline
{

// 将 sensor_msgs::msg::Imu 转换为内部统一的 SensorFrame（ImuData）。
// Imu 消息是定长结构体，不需要像点云那样用迭代器解析，直接取字段值即可。
class ImuConverter : public Converter<sensor_msgs::msg::Imu>
{
public:
  using Converter::Converter;

  SensorFramePtr convert(
    const sensor_msgs::msg::Imu::ConstSharedPtr & msg) override;
};

}  // namespace sensor_pipeline

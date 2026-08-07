#pragma once

#include <sensor_msgs/msg/image.hpp>

#include "sensor_pipeline/converter.hpp"

namespace sensor_pipeline
{

// 将 sensor_msgs::msg::Image 转换为内部统一的 SensorFrame（CameraData）。
// 只做数据搬运和完整性校验，不解析具体像素格式（bgr8/mono8/... 的解读留给
// 需要处理图像内容的 processor，本层不引入 OpenCV/cv_bridge 依赖）。
class CameraConverter : public Converter<sensor_msgs::msg::Image>
{
public:
  using Converter::Converter;

  SensorFramePtr convert(
    const sensor_msgs::msg::Image::ConstSharedPtr & msg) override;
};

}  // namespace sensor_pipeline

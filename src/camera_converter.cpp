#include "sensor_pipeline/camera_converter.hpp"

#include <utility>

namespace sensor_pipeline
{

SensorFramePtr CameraConverter::convert(
  const sensor_msgs::msg::Image::ConstSharedPtr & msg)
{
  if (!msg || msg->width == 0 || msg->height == 0 || msg->encoding.empty()) {
    mark_failed();
    return nullptr;
  }

  // step = 每行实际占用字节数（可能因内存对齐大于 width*通道数）。
  // 用它校验 data 是否完整，比只检查 width/height 更能发现被截断的图像数据。
  const size_t expected_size = static_cast<size_t>(msg->step) * msg->height;
  if (msg->data.size() != expected_size) {
    mark_failed();
    return nullptr;
  }

  auto frame = make_frame(
    SensorType::CAMERA,
    to_timestamp_ns(msg->header.stamp.sec, msg->header.stamp.nanosec),
    msg->header.frame_id);

  CameraData data;
  data.width = msg->width;
  data.height = msg->height;
  data.encoding = msg->encoding;
  data.image_data = msg->data;   // 原样搬运，不解析像素内容

  frame->payload = std::move(data);
  return frame;
}

}  // namespace sensor_pipeline

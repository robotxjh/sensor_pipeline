#include "sensor_pipeline/imu_converter.hpp"

#include <utility>

namespace sensor_pipeline
{

SensorFramePtr ImuConverter::convert(
  const sensor_msgs::msg::Imu::ConstSharedPtr & msg)
{
  if (!msg) {
    mark_failed();
    return nullptr;
  }

  auto frame = make_frame(
    SensorType::IMU,
    to_timestamp_ns(msg->header.stamp.sec, msg->header.stamp.nanosec),
    msg->header.frame_id);

  ImuData data;

  data.linear_acceleration[0] = msg->linear_acceleration.x;
  data.linear_acceleration[1] = msg->linear_acceleration.y;
  data.linear_acceleration[2] = msg->linear_acceleration.z;

  data.angular_velocity[0] = msg->angular_velocity.x;
  data.angular_velocity[1] = msg->angular_velocity.y;
  data.angular_velocity[2] = msg->angular_velocity.z;

  // REP 145 约定：orientation_covariance[0] == -1 表示该 IMU 驱动不提供绝对姿态数据。
  // 此时保留 ImuData::orientation 的默认单位四元数，不写入无意义的零值，
  // 避免下游 fusion_processor 把"未提供"误当成"测量值恰好为零"。
  const bool orientation_valid = msg->orientation_covariance[0] != -1.0;
  if (orientation_valid) {
    data.orientation[0] = msg->orientation.x;
    data.orientation[1] = msg->orientation.y;
    data.orientation[2] = msg->orientation.z;
    data.orientation[3] = msg->orientation.w;
  }

  frame->payload = std::move(data);
  return frame;
}

}  // namespace sensor_pipeline

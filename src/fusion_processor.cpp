#include "sensor_pipeline/fusion_processor.hpp"

#include <algorithm>
#include <variant>

namespace sensor_pipeline
{

namespace
{
int64_t abs_diff(int64_t a, int64_t b)
{
  const int64_t d = a - b;
  return d < 0 ? -d : d;
}
}  // namespace

FusionProcessor::FusionProcessor(int64_t sync_tolerance_ns, bool enabled)
: Processor("fusion_processor", enabled),
  sync_tolerance_ns_(sync_tolerance_ns)
{
}

bool FusionProcessor::process(SensorFramePtr & frame)
{
  if (!enabled() || !frame) {
    return true;
  }

  std::lock_guard<std::mutex> lock(mutex_);

  switch (frame->type) {
    case SensorType::IMU:
      latest_imu_ = frame;
      break;
    case SensorType::CAMERA:
      latest_camera_ = frame;
      break;
    case SensorType::LIDAR: {
      auto fused = try_fuse_locked(frame);
      if (fused) {
        pending_fused_ = fused;
      }
      break;
    }
    default:
      break;
  }

  return true;   // 原始单传感器帧继续沿链路传递，不受融合逻辑影响
}

SensorFramePtr FusionProcessor::try_fuse_locked(const SensorFramePtr & lidar_frame) const
{
  if (!latest_imu_) {
    return nullptr;   // 还没收到过 IMU 数据，不具备融合条件
  }

  const int64_t imu_diff = abs_diff(lidar_frame->timestamp_ns, latest_imu_->timestamp_ns);
  if (imu_diff > sync_tolerance_ns_) {
    return nullptr;   // 时间差超出容差，不强行融合
  }

  const bool has_camera = latest_camera_ &&
    abs_diff(lidar_frame->timestamp_ns, latest_camera_->timestamp_ns) <= sync_tolerance_ns_;

  try {
    const auto & lidar_data = std::get<LidarData>(lidar_frame->payload);
    const auto & imu_data = std::get<ImuData>(latest_imu_->payload);

    auto fused = std::make_shared<SensorFrame>();
    fused->type = SensorType::FUSED;
    fused->timestamp_ns = lidar_frame->timestamp_ns;
    fused->frame_id = lidar_frame->frame_id;
    fused->sensor_id = "fusion";

    FusedData data;

    // 位置：Lidar 点云质心近似（占位实现，非真实定位算法）
    if (lidar_data.point_count > 0) {
      double sum_x = 0.0, sum_y = 0.0, sum_z = 0.0;
      const size_t stride = lidar_data.fields_per_point;
      for (size_t i = 0; i + 2 < lidar_data.points.size(); i += stride) {
        sum_x += lidar_data.points[i];
        sum_y += lidar_data.points[i + 1];
        sum_z += lidar_data.points[i + 2];
      }
      data.position[0] = sum_x / lidar_data.point_count;
      data.position[1] = sum_y / lidar_data.point_count;
      data.position[2] = sum_z / lidar_data.point_count;
    }

    // 姿态：直接采用 IMU 数据
    data.orientation[0] = imu_data.orientation[0];
    data.orientation[1] = imu_data.orientation[1];
    data.orientation[2] = imu_data.orientation[2];
    data.orientation[3] = imu_data.orientation[3];

    // 置信度：时间差越小、命中的传感器越多，置信度越高
    const double imu_score = 1.0 - static_cast<double>(imu_diff) /
      static_cast<double>(sync_tolerance_ns_);
    double confidence = std::clamp(imu_score, 0.0, 1.0);
    data.source_sensor_ids = {lidar_frame->sensor_id, latest_imu_->sensor_id};

    if (has_camera) {
      confidence = std::min(1.0, confidence + 0.1);   // 相机同步命中，略微提升置信度
      data.source_sensor_ids.push_back(latest_camera_->sensor_id);
    }
    data.confidence = confidence;

    fused->payload = std::move(data);
    fused->is_fused = true;
    return fused;
  } catch (const std::bad_variant_access &) {
    // 理论上不应发生（converter 已保证 type 与 payload 一致），兜底防御
    return nullptr;
  }
}

std::optional<SensorFramePtr> FusionProcessor::try_take_extra()
{
  std::lock_guard<std::mutex> lock(mutex_);
  if (!pending_fused_) {
    return std::nullopt;
  }
  auto result = pending_fused_;
  pending_fused_.reset();
  return result;
}

}  // namespace sensor_pipeline

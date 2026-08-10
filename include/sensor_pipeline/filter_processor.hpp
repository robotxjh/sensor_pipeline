#pragma once

#include <cstddef>
#include <deque>
#include <mutex>
#include <string>
#include <unordered_map>

#include "sensor_pipeline/processor.hpp"

namespace sensor_pipeline
{

// 基于滑动窗口 + 标准差的离群点检测。
// 对每个 sensor_id 独立维护最近 window_size 个样本值，
// 新样本偏离均值超过 outlier_threshold * 标准差时判定为离群帧并丢弃。
//
// 不同 payload 类型取的“样本值”含义不同（见 .cpp 中 extract_sample）：
// Lidar 取点云平均距离，Imu 取加速度模长，Fused 取位置模长，
// Camera 没有天然的标量可判断离群，直接放行。
class FilterProcessor : public Processor
{
public:
  explicit FilterProcessor(
    size_t window_size = 5,
    double outlier_threshold = 2.0,
    bool enabled = true);

  bool process(SensorFramePtr & frame) override;

private:
  double extract_sample(const SensorFrame & frame) const;
  bool is_outlier(const std::string & sensor_id, double value);

  size_t window_size_;
  double outlier_threshold_;

  // 同一实例可能被 processor_worker 的多个线程并发调用（处理不同帧），
  // 内部状态必须加锁保护。
  mutable std::mutex windows_mutex_;
  std::unordered_map<std::string, std::deque<double>> windows_;
};

}  // namespace sensor_pipeline

#pragma once

#include <cstdint>
#include <mutex>
#include <optional>

#include "sensor_pipeline/processor.hpp"

namespace sensor_pipeline
{

// 以 Lidar 帧为触发锚点，与缓存的最近一帧 IMU / Camera 数据做时间对齐融合。
// 融合结果通过重写基类的 try_take_extra() 对外产出（详见 processor.hpp 注释），
// 而不是自定义一个只有它自己认识的方法名，这样线程池能纯粹靠基类指针统一调用。
//
// 当前位置/姿态计算为简化占位实现（Lidar 点云质心近似位置、IMU 姿态
// 直接作为融合姿态），并非真实融合算法（如 EKF）。真实算法后续可直接
// 替换 try_fuse_locked() 的内部实现，时间对齐/缓存/触发框架无需改动。
class FusionProcessor : public Processor
{
public:
  explicit FusionProcessor(int64_t sync_tolerance_ns, bool enabled = true);

  bool process(SensorFramePtr & frame) override;
  std::optional<SensorFramePtr> try_take_extra() override;

private:
  SensorFramePtr try_fuse_locked(const SensorFramePtr & lidar_frame) const;

  int64_t sync_tolerance_ns_;

  mutable std::mutex mutex_;
  SensorFramePtr latest_imu_;
  SensorFramePtr latest_camera_;
  SensorFramePtr pending_fused_;
};

}  // namespace sensor_pipeline

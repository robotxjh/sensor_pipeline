#pragma once

#include <cstdint>
#include <mutex>
#include <string>
#include <unordered_map>

#include "sensor_pipeline/processor.hpp"

namespace sensor_pipeline
{

// 统计各传感器数据流经过 pipeline 的情况（总帧数、分传感器帧数、频率）。
// 与 filter_processor 不同：process() 永远返回 true，绝不丢帧——
// 统计模块只负责“观察”，不应该影响数据流向。
class StatsProcessor : public Processor
{
public:
  // 对外暴露的统计快照，通过 get_snapshot() 一次性拷贝获取，
  // 避免调用方直接接触内部还在被并发写入的数据结构。
  struct Snapshot
  {
    uint64_t total_count{0};
    std::unordered_map<std::string, uint64_t> per_sensor_count;
    // 按传感器时间戳（而非系统墙钟）计算的平均频率，
    // 离线回放 bag 包时也能反映传感器真实采集频率，而非回放速度。
    std::unordered_map<std::string, double> per_sensor_rate_hz;
  };

  explicit StatsProcessor(bool enabled = true);

  bool process(SensorFramePtr & frame) override;

  Snapshot get_snapshot() const;
  void reset();

private:
  struct SensorStat
  {
    uint64_t count{0};
    int64_t first_ts_ns{-1};
    int64_t last_ts_ns{-1};
  };

  // 同一实例可能被 processor_worker 的多个线程并发调用，内部状态需要加锁。
  mutable std::mutex mutex_;
  uint64_t total_count_{0};
  std::unordered_map<std::string, SensorStat> per_sensor_;
};

}  // namespace sensor_pipeline

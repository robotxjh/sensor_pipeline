#include "sensor_pipeline/stats_processor.hpp"

namespace sensor_pipeline
{

StatsProcessor::StatsProcessor(bool enabled)
: Processor("stats_processor", enabled)
{
}

bool StatsProcessor::process(SensorFramePtr & frame)
{
  if (!enabled() || !frame) {
    return true;   // 观察者角色：被禁用或帧为空都不影响数据流，直接放行
  }

  std::lock_guard<std::mutex> lock(mutex_);
  ++total_count_;

  auto & stat = per_sensor_[frame->sensor_id];
  ++stat.count;

  if (stat.first_ts_ns < 0) {
    stat.first_ts_ns = frame->timestamp_ns;
  }
  stat.last_ts_ns = frame->timestamp_ns;

  return true;
}

StatsProcessor::Snapshot StatsProcessor::get_snapshot() const
{
  std::lock_guard<std::mutex> lock(mutex_);

  Snapshot snapshot;
  snapshot.total_count = total_count_;

  for (const auto & [sensor_id, stat] : per_sensor_) {
    snapshot.per_sensor_count[sensor_id] = stat.count;

    const int64_t span_ns = stat.last_ts_ns - stat.first_ts_ns;
    double rate_hz = 0.0;
    // 至少要有 2 帧且时间跨度为正，才能算出有意义的频率；
    // 只有 1 帧时首尾时间戳相同，span 为 0，直接给 0 避免除零。
    if (stat.count > 1 && span_ns > 0) {
      const double span_sec = static_cast<double>(span_ns) / 1e9;
      rate_hz = static_cast<double>(stat.count - 1) / span_sec;
    }
    snapshot.per_sensor_rate_hz[sensor_id] = rate_hz;
  }

  return snapshot;
}

void StatsProcessor::reset()
{
  std::lock_guard<std::mutex> lock(mutex_);
  total_count_ = 0;
  per_sensor_.clear();
}

}  // namespace sensor_pipeline

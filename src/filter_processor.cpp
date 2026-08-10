#include "sensor_pipeline/filter_processor.hpp"


#include <cmath>
#include <numeric>
#include <type_traits>

namespace sensor_pipeline
{

FilterProcessor::FilterProcessor(size_t window_size, double outlier_threshold, bool enabled)
: Processor("filter_processor", enabled),
  window_size_(window_size),
  outlier_threshold_(outlier_threshold)
{
}

double FilterProcessor::extract_sample(const SensorFrame & frame) const
{
  return std::visit(
    [](const auto & data) -> double {
      //std::decay_t<...>：C++14 引入的类型萃取工具（相当于 std::decay<...>::type）。它的作用是剥掉类型里的所有 const、引用（&）等修饰符，还原出干净的原始类本身。
      using T = std::decay_t<decltype(data)>;  //decltype(data)：获取当前 data 的表达式类型. 

      if constexpr (std::is_same_v<T, LidarData>) {
        if (data.point_count == 0) {
          return 0.0;
        }
        double sum = 0.0;
        const size_t stride = data.fields_per_point;      //步长
        for (size_t i = 0; i + 2 < data.points.size(); i += stride) {
          const double x = data.points[i];
          const double y = data.points[i + 1];
          const double z = data.points[i + 2];
          sum += std::sqrt(x * x + y * y + z * z);
        }
        return sum / static_cast<double>(data.point_count);
      } else if constexpr (std::is_same_v<T, ImuData>) {
        const auto & a = data.linear_acceleration;
        return std::sqrt(a[0] * a[0] + a[1] * a[1] + a[2] * a[2]);
      } else if constexpr (std::is_same_v<T, FusedData>) {
        const auto & p = data.position;
        return std::sqrt(p[0] * p[0] + p[1] * p[1] + p[2] * p[2]);
      } else {
        return 0.0;   // CameraData：process() 已提前拦截，不会走到这里
      }
    },
    frame.payload);
}

bool FilterProcessor::is_outlier(const std::string & sensor_id, double value)
{
  std::lock_guard<std::mutex> lock(windows_mutex_);
  auto & window = windows_[sensor_id];

  if (window.size() < window_size_) {
    // 基线数据不足，先积累，不做判定
    window.push_back(value);
    return false;
  }

  const double mean = std::accumulate(window.begin(), window.end(), 0.0) / window.size();
  double sq_sum = 0.0;
  for (double v : window) {
    sq_sum += (v - mean) * (v - mean);
  }
  const double stddev = std::sqrt(sq_sum / window.size());

  constexpr double kEpsilon = 1e-9;
  // stddev 接近 0 说明信号本身高度稳定（如静止 IMU 的重力读数、静态场景雷达距离），
  // 此时不应用绝对阈值判定离群——浮点数计算的微小抖动会被误判为离群点，
  // 并且一旦误判会导致窗口永久停止更新（见下方 !outlier 才更新窗口的逻辑），
  // 造成后续所有帧被永久拒绝。方差过小时直接放行更合理。
  const bool outlier = (stddev > kEpsilon)
    ? (std::abs(value - mean) > outlier_threshold_ * stddev)
    : false;

  if (!outlier) {
    // 只有正常值才更新窗口，避免离群点污染后续的判定基线
    window.push_back(value);
    window.pop_front();
  }
  return outlier;
}

bool FilterProcessor::process(SensorFramePtr & frame)
{
  if (!enabled()) {
    return true;   // 被禁用时直接放行，不做任何处理
  }
  if (!frame) {    //空指针检查
    return false;
  }

  if (frame->is_type(SensorType::CAMERA)) {
    frame->is_filtered = true;
    return true;
  }

  const double sample = extract_sample(*frame);
  if (is_outlier(frame->sensor_id, sample)) {
    return false;   // 离群帧，丢弃，pipeline 不再往后传
  }

  frame->is_filtered = true;
  return true;
}

}  // namespace sensor_pipeline

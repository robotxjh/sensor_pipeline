#pragma once

#include <atomic>
#include <optional>
#include <string>
#include <utility>

#include "sensor_pipeline/sensor_frame.hpp"

namespace sensor_pipeline
{

// Processor：处理阶段的抽象基类，是本项目运行时多态的核心。
// filter_processor / fusion_processor / stats_processor 均继承自此类，
// pipeline/processor_worker 通过 std::vector<std::shared_ptr<Processor>> 持有它们，
// 依次调用 process()，编译期不知道具体类型，靠虚函数表动态分发。
//
// 线程安全要求：由于 processor_worker 是通用线程池，同一个 Processor 实例
// 可能被多个工作线程并发调用（处理不同的帧）。子类若维护内部状态
// （如计数器、滑动窗口缓存），必须自行加锁保证线程安全；本基类不提供互斥保护。
class Processor
{
public:
  explicit Processor(std::string name, bool enabled = true)
  : name_(std::move(name)), enabled_(enabled)
  {
  }

  virtual ~Processor() = default;

  // 处理一帧数据（原地修改 frame 指向的内容）。
  // 返回 false 表示该帧应被丢弃，pipeline 不再将其传递给后续 processor
  // （例如 filter_processor 判定为离群点时）。
  // 返回 true 表示处理成功（或该 processor 被禁用、直接放行），继续往下传。
  virtual bool process(SensorFramePtr & frame) = 0;

  // 部分 processor（如 fusion_processor）从多帧输入产出全新的帧（N:1 关系），
  // 无法通过 process() 的返回值传递（process() 是 1:1 接口）。
  // 线程池在跑完处理链后统一调用此接口获取"额外产出的帧"，默认无额外产出；
  // 需要产出额外帧的子类重写此方法。调用方无需知道是哪个子类在产出，
  // 保持纯粹的基类多态调用，不依赖 dynamic_cast。
  virtual std::optional<SensorFramePtr> try_take_extra() { return std::nullopt; }

  const std::string & name() const { return name_; }

  bool enabled() const { return enabled_.load(); }

  // 可能从与 process() 不同的线程调用（例如 ROS 参数回调线程），
  // 故 enabled_ 用 atomic 而非普通 bool。
  void set_enabled(bool enabled) { enabled_.store(enabled); }

private:
  std::string name_;
  std::atomic<bool> enabled_;
};

}  // namespace sensor_pipeline

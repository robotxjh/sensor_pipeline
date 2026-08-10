#pragma once

#include <atomic>
#include <cstddef>
#include <memory>
#include <thread>
#include <vector>

#include "sensor_pipeline/processor.hpp"
#include "sensor_pipeline/thread_safe_queue.hpp"

namespace sensor_pipeline
{

// 通用处理线程池：驱动 filter/fusion/stats 等 Processor 责任链。
// 通过 std::vector<std::shared_ptr<Processor>> 持有处理链，process() 的调用
// 完全基于基类指针的虚函数分发——线程池本身不知道、也不需要知道
// 具体某个位置放的是 FilterProcessor 还是 FusionProcessor，
// 这是"通用"二字的体现。
class ProcessorWorker
{
public:
  ProcessorWorker(
    std::vector<std::shared_ptr<Processor>> processors,
    size_t thread_pool_size,
    size_t queue_capacity,
    QueueFullPolicy queue_policy = QueueFullPolicy::DROP_OLDEST);

  ~ProcessorWorker();

  ProcessorWorker(const ProcessorWorker &) = delete;
  ProcessorWorker & operator=(const ProcessorWorker &) = delete;

  // 启动线程池。构造时不自动启动，由调用方（pipeline）显式控制启动时机。
  void start();

  // 停止线程池：关闭输入/输出队列以唤醒所有阻塞线程，随后 join 所有工作线程。
  // 析构函数会自动调用，也可提前手动调用以实现优雅退出。
  void stop();

  // 提交一帧待处理数据（由 pipeline 在收到 converter 输出后调用）。
  bool submit(SensorFramePtr frame);

  // 处理完成的帧（正常存活的原始帧 + fusion 额外产出的融合帧）都汇入这里，
  // pipeline_node 从此队列取出用于发布。
  ThreadSafeQueue<SensorFramePtr> & output_queue() { return output_queue_; }

private:
  void worker_loop();

  std::vector<std::shared_ptr<Processor>> processors_;
  ThreadSafeQueue<SensorFramePtr> input_queue_;
  ThreadSafeQueue<SensorFramePtr> output_queue_;

  size_t thread_pool_size_;
  std::vector<std::thread> threads_;
  std::atomic<bool> running_{false};
};

}  // namespace sensor_pipeline

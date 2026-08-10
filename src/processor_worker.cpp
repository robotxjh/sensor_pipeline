#include "sensor_pipeline/processor_worker.hpp"

#include <utility>

namespace sensor_pipeline
{

ProcessorWorker::ProcessorWorker(
  std::vector<std::shared_ptr<Processor>> processors,
  size_t thread_pool_size,
  size_t queue_capacity,
  QueueFullPolicy queue_policy)
: processors_(std::move(processors)),
  input_queue_(queue_capacity, queue_policy),
  output_queue_(queue_capacity, queue_policy),
  thread_pool_size_(thread_pool_size)
{
}

ProcessorWorker::~ProcessorWorker()
{
  stop();
}

void ProcessorWorker::start()
{
  if (running_.exchange(true)) {
    return;   // 已在运行，避免重复启动
  }
  threads_.reserve(thread_pool_size_);
  for (size_t i = 0; i < thread_pool_size_; ++i) {
    threads_.emplace_back(&ProcessorWorker::worker_loop, this); //emplace_back 直接在 threads_ 里构造一个 std::thread
  }
}

void ProcessorWorker::stop()
{
  if (!running_.exchange(false)) {
    return;   // 未运行或已停止，避免重复 join
  }
  input_queue_.shutdown();
  output_queue_.shutdown();
  for (auto & t : threads_) {
    if (t.joinable()) {
      t.join();
    }
  }
  threads_.clear();
}

bool ProcessorWorker::submit(SensorFramePtr frame)
{
  return input_queue_.push(std::move(frame));
}

void ProcessorWorker::worker_loop()
{
  while (auto frame_opt = input_queue_.wait_and_pop()) {
    SensorFramePtr frame = std::move(*frame_opt);

    bool keep = true;
    for (auto & p : processors_) {
      // 运行时多态：编译期不知道 p 具体指向哪个子类，
      // 靠虚函数表动态分发到 FilterProcessor / FusionProcessor / StatsProcessor 的实现。
      keep = p->process(frame);
      if (!keep) {
        break;   // 被某个 processor（如离群点检测）拒绝，提前终止这条处理链
      }
    }

    if (keep && frame) {
      output_queue_.push(frame);
    }

    // 处理链跑完后，统一轮询每个 processor 是否有额外产出的帧。
    // 同样是纯基类接口调用，线程池不需要知道具体是谁在产出。
    for (auto & p : processors_) {
      if (auto extra = p->try_take_extra()) {
        output_queue_.push(std::move(*extra));
      }
    }
  }
  // input_queue_ 已 shutdown 且耗尽，线程自然退出，无需额外标志位
}

}  // namespace sensor_pipeline

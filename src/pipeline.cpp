#include "sensor_pipeline/pipeline.hpp"

#include <utility>

#include "sensor_pipeline/filter_processor.hpp"
#include "sensor_pipeline/fusion_processor.hpp"

namespace sensor_pipeline
{

namespace
{
std::vector<std::shared_ptr<Processor>> build_processors(
  const PipelineConfig & config,
  std::shared_ptr<StatsProcessor> & stats_out)
{
  std::vector<std::shared_ptr<Processor>> processors;

  processors.push_back(std::make_shared<FilterProcessor>(
    config.filter_window_size, config.filter_outlier_threshold, config.enable_filter));

  processors.push_back(std::make_shared<FusionProcessor>(
    config.fusion_sync_tolerance_ns, config.enable_fusion));

  auto stats = std::make_shared<StatsProcessor>(config.enable_stats);
  stats_out = stats;
  processors.push_back(stats);   // 责任链顺序：filter -> fusion -> stats

  return processors;
}
}  // namespace

Pipeline::Pipeline(const PipelineConfig & config)
: lidar_converter_(config.lidar_sensor_id),
  imu_converter_(config.imu_sensor_id),
  camera_converter_(config.camera_sensor_id)
{
  auto processors = build_processors(config, stats_processor_);
  worker_ = std::make_unique<ProcessorWorker>(
    std::move(processors), config.thread_pool_size, config.queue_capacity, config.queue_policy);
}

Pipeline::~Pipeline()
{
  stop();
}

void Pipeline::start()
{
  worker_->start();
}

void Pipeline::stop()
{
  if (worker_) {
    worker_->stop();
  }
}

void Pipeline::on_lidar(const sensor_msgs::msg::LaserScan::ConstSharedPtr & msg)
{
  auto frame = lidar_converter_.convert(msg);
  if (frame) {
    worker_->submit(std::move(frame));
  }
}

void Pipeline::on_imu(const sensor_msgs::msg::Imu::ConstSharedPtr & msg)
{
  auto frame = imu_converter_.convert(msg);
  if (frame) {
    worker_->submit(std::move(frame));
  }
}

void Pipeline::on_camera(const sensor_msgs::msg::Image::ConstSharedPtr & msg)
{
  auto frame = camera_converter_.convert(msg);
  if (frame) {
    worker_->submit(std::move(frame));
  }
}

ThreadSafeQueue<SensorFramePtr> & Pipeline::output_queue()
{
  return worker_->output_queue();
}

StatsProcessor::Snapshot Pipeline::stats_snapshot() const
{
  return stats_processor_->get_snapshot();
}

}  // namespace sensor_pipeline

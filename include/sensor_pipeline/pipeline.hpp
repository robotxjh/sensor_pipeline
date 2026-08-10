#pragma once

#include <memory>
#include <string>

#include <sensor_msgs/msg/laser_scan.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/image.hpp>

#include "sensor_pipeline/lidar_converter.hpp"
#include "sensor_pipeline/imu_converter.hpp"
#include "sensor_pipeline/camera_converter.hpp"
#include "sensor_pipeline/processor_worker.hpp"
#include "sensor_pipeline/stats_processor.hpp"

namespace sensor_pipeline
{

// Pipeline 的可配置参数，字段与 config/pipeline_params.yaml 一一对应，
// 由 pipeline_node 读取 ROS 参数后填充，传入构造函数。
// Pipeline 本身不直接读 ROS 参数，这样才能脱离 ROS 运行时单独构造和测试。
struct PipelineConfig
{
  std::string lidar_sensor_id{"lidar_front"};
  std::string imu_sensor_id{"imu_main"};
  std::string camera_sensor_id{"camera_front"};

  size_t queue_capacity{100};
  QueueFullPolicy queue_policy{QueueFullPolicy::DROP_OLDEST};
  size_t thread_pool_size{4};

  bool enable_filter{true};
  size_t filter_window_size{5};
  double filter_outlier_threshold{2.0};

  bool enable_fusion{true};
  int64_t fusion_sync_tolerance_ns{50LL * 1000000LL};   // 默认 50ms

  bool enable_stats{true};
};

// Pipeline：编排层，串联 converter -> processor_worker，是解耦 ROS 与核心逻辑的关键。
// 只依赖 ROS 消息类型（用于 convert() 的参数），不依赖 rclcpp 运行时
// （不需要 rclcpp::init()/spin()），因此可以在纯 gtest 环境下直接构造
// sensor_msgs 消息对象、调用 on_lidar()/on_imu()/on_camera()，验证整条编排逻辑。
class Pipeline
{
public:
  explicit Pipeline(const PipelineConfig & config);
  ~Pipeline();

  Pipeline(const Pipeline &) = delete;
  Pipeline & operator=(const Pipeline &) = delete;

  void start();
  void stop();

  // 供 pipeline_node 在对应话题的订阅回调里调用。
  // 内部完成 转换(converter) -> 提交处理(processor_worker) 全过程。
  void on_lidar(const sensor_msgs::msg::LaserScan::ConstSharedPtr & msg);
  void on_imu(const sensor_msgs::msg::Imu::ConstSharedPtr & msg);
  void on_camera(const sensor_msgs::msg::Image::ConstSharedPtr & msg);

  // 处理完成的帧（含 fusion 额外产出的融合帧）从这里取出，供节点发布。
  ThreadSafeQueue<SensorFramePtr> & output_queue();

  // 读取当前统计快照（线程安全，见 StatsProcessor::get_snapshot 实现）。
  StatsProcessor::Snapshot stats_snapshot() const;

private:
  LidarConverter lidar_converter_;
  ImuConverter imu_converter_;
  CameraConverter camera_converter_;

  // 持有具体类型指针用于查询快照；processor_worker 内部调度仍是纯 Processor 基类多态，
  // 两者不冲突：多态用于"统一调度未知的一批处理器"，这里是"我知道自己创建了什么"。
  std::shared_ptr<StatsProcessor> stats_processor_;
  std::unique_ptr<ProcessorWorker> worker_;
};

}  // namespace sensor_pipeline

#pragma once

#include <memory>
#include <string>
#include <thread>

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>

#include "sensor_pipeline/pipeline.hpp"

namespace sensor_pipeline
{

// PipelineNode：Pipeline 的 ROS2 节点外壳。
// 只负责"ROS 世界"的事情——订阅话题、读参数、发布结果、打日志；
// 核心编排逻辑全部委托给 Pipeline，本类不重复实现任何处理逻辑。
class PipelineNode : public rclcpp::Node
{
public:
  PipelineNode();
  ~PipelineNode() override;

  PipelineNode(const PipelineNode &) = delete;
  PipelineNode & operator=(const PipelineNode &) = delete;

private:
  PipelineConfig load_config();

  // 后台线程：持续从 pipeline_->output_queue() 取帧，只发布 FUSED 类型帧。
  // 原始帧（已滤波的 lidar/imu/camera）在这里被消费掉，不再对外发布，
  // 它们的价值已经体现在 stats_processor 的统计里。
  void drain_output_loop();

  // 定时器回调：按 stats_publish_rate_hz 周期读取统计快照并打印日志。
  // 未额外定义统计消息类型，避免违背"不自定义 msg"的既定决策。
  void log_stats();

  std::unique_ptr<Pipeline> pipeline_;

  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr lidar_sub_;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_sub_;
  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr camera_sub_;

  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr output_pub_;
  rclcpp::TimerBase::SharedPtr stats_timer_;

  std::string output_frame_id_;
  std::thread drain_thread_;
};

}  // namespace sensor_pipeline

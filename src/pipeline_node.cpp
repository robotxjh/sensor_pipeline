#include "sensor_pipeline/pipeline_node.hpp"

#include <variant>

namespace sensor_pipeline
{

namespace
{
// yaml 里的 queue_full_policy 是字符串，队列内部只认类型安全的枚举，
// 字符串到枚举的转换集中在这里完成（读取参数处），不散落到核心逻辑层。
QueueFullPolicy parse_queue_policy(const std::string & s, const rclcpp::Logger & logger)
{
  if (s == "block") {
    return QueueFullPolicy::BLOCK;
  } else if (s == "drop_oldest") {
    return QueueFullPolicy::DROP_OLDEST;
  } else if (s == "drop_newest") {
    return QueueFullPolicy::DROP_NEWEST;
  }
  RCLCPP_WARN(logger, "未知的 queue_full_policy '%s'，回退为 drop_oldest", s.c_str());
  return QueueFullPolicy::DROP_OLDEST;
}
}  // namespace

PipelineNode::PipelineNode()
: rclcpp::Node("pipeline_node")
{
  auto config = load_config();
  pipeline_ = std::make_unique<Pipeline>(config);

  // ---------- 订阅三路传感器话题 ----------
  const auto lidar_topic = declare_parameter<std::string>("lidar_topic", "/lidar/points");
  const auto imu_topic = declare_parameter<std::string>("imu_topic", "/imu/data");
  const auto camera_topic = declare_parameter<std::string>("camera_topic", "/camera/image_raw");
  const auto output_topic = declare_parameter<std::string>(
    "output_topic", "/sensor_pipeline/fused_output");

  rclcpp::QoS qos(rclcpp::KeepLast(10));

  lidar_sub_ = create_subscription<sensor_msgs::msg::LaserScan>(
    lidar_topic, qos,
    [this](sensor_msgs::msg::LaserScan::ConstSharedPtr msg) {
      pipeline_->on_lidar(msg);
    });

  imu_sub_ = create_subscription<sensor_msgs::msg::Imu>(
    imu_topic, qos,
    [this](sensor_msgs::msg::Imu::ConstSharedPtr msg) {
      pipeline_->on_imu(msg);
    });

  camera_sub_ = create_subscription<sensor_msgs::msg::Image>(
    camera_topic, qos,
    [this](sensor_msgs::msg::Image::ConstSharedPtr msg) {
      pipeline_->on_camera(msg);
    });

  output_pub_ = create_publisher<geometry_msgs::msg::PoseStamped>(output_topic, qos);

  // ---------- 启动 pipeline 与后台取结果线程 ----------
  pipeline_->start();
  drain_thread_ = std::thread(&PipelineNode::drain_output_loop, this);

  // ---------- 统计日志定时器 ----------
  const double stats_rate_hz = declare_parameter<double>("stats_publish_rate_hz", 1.0);
  const bool enable_stats = config.enable_stats;
  if (enable_stats && stats_rate_hz > 0.0) {
    const auto period = std::chrono::duration<double>(1.0 / stats_rate_hz);
    stats_timer_ = create_wall_timer(
      std::chrono::duration_cast<std::chrono::milliseconds>(period),
      std::bind(&PipelineNode::log_stats, this));
  }

  RCLCPP_INFO(get_logger(), "sensor_pipeline 节点已启动");
}

PipelineNode::~PipelineNode()
{
  // pipeline_->stop() 会 shutdown 内部所有队列（含 output_queue）并 join 处理线程池，
  // drain_thread_ 阻塞在 output_queue().wait_and_pop() 上，队列 shutdown 后会收到
  // nullopt 自然退出循环，随后可以安全 join。
  if (pipeline_) {
    pipeline_->stop();
  }
  if (drain_thread_.joinable()) {
    drain_thread_.join();
  }
}

PipelineConfig PipelineNode::load_config()
{
  PipelineConfig config;

  config.lidar_sensor_id = declare_parameter<std::string>("lidar_sensor_id", "lidar_front");
  config.imu_sensor_id = declare_parameter<std::string>("imu_sensor_id", "imu_main");
  config.camera_sensor_id = declare_parameter<std::string>("camera_sensor_id", "camera_front");

  config.queue_capacity = static_cast<size_t>(
    declare_parameter<int>("queue_capacity", 100));
  const auto policy_str = declare_parameter<std::string>("queue_full_policy", "drop_oldest");
  config.queue_policy = parse_queue_policy(policy_str, get_logger());

  config.thread_pool_size = static_cast<size_t>(
    declare_parameter<int>("thread_pool_size", 4));

  config.enable_filter = declare_parameter<bool>("enable_filter", true);
  config.filter_window_size = static_cast<size_t>(
    declare_parameter<int>("filter_window_size", 5));
  config.filter_outlier_threshold = declare_parameter<double>("outlier_threshold", 2.0);

  config.enable_fusion = declare_parameter<bool>("enable_fusion", true);
  const double sync_tolerance_ms = declare_parameter<double>("sync_time_tolerance_ms", 50.0);
  config.fusion_sync_tolerance_ns = static_cast<int64_t>(sync_tolerance_ms * 1000000.0);

  config.enable_stats = declare_parameter<bool>("enable_stats", true);

  output_frame_id_ = declare_parameter<std::string>("output_frame_id", "base_link");

  return config;
}

void PipelineNode::drain_output_loop()
{
  while (auto frame_opt = pipeline_->output_queue().wait_and_pop()) {
    const SensorFramePtr & frame = *frame_opt;
    if (!frame || frame->type != SensorType::FUSED) {
      continue;   // 只发布融合结果，原始帧已通过 stats_processor 体现价值，此处丢弃
    }

    const auto & data = std::get<FusedData>(frame->payload);

    geometry_msgs::msg::PoseStamped pose_msg;
    pose_msg.header.frame_id = output_frame_id_;
    pose_msg.header.stamp.sec = static_cast<int32_t>(frame->timestamp_ns / 1000000000LL);
    pose_msg.header.stamp.nanosec = static_cast<uint32_t>(frame->timestamp_ns % 1000000000LL);

    pose_msg.pose.position.x = data.position[0];
    pose_msg.pose.position.y = data.position[1];
    pose_msg.pose.position.z = data.position[2];
    pose_msg.pose.orientation.x = data.orientation[0];
    pose_msg.pose.orientation.y = data.orientation[1];
    pose_msg.pose.orientation.z = data.orientation[2];
    pose_msg.pose.orientation.w = data.orientation[3];

    output_pub_->publish(pose_msg);
  }
}

void PipelineNode::log_stats()
{
  const auto snapshot = pipeline_->stats_snapshot();
  RCLCPP_INFO(get_logger(), "总处理帧数: %lu", snapshot.total_count);
  for (const auto & [sensor_id, count] : snapshot.per_sensor_count) {
    const double rate = snapshot.per_sensor_rate_hz.count(sensor_id)
      ? snapshot.per_sensor_rate_hz.at(sensor_id) : 0.0;
    RCLCPP_INFO(get_logger(), "  %s: %lu 帧, %.2f Hz", sensor_id.c_str(), count, rate);
  }
}

}  // namespace sensor_pipeline

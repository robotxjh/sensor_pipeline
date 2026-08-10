#include <gtest/gtest.h>

#include <chrono>
#include <future>
#include <optional>
#include <set>
#include <thread>

#include <sensor_msgs/msg/laser_scan.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/image.hpp>

#include "sensor_pipeline/pipeline.hpp"

using namespace sensor_pipeline;
using namespace std::chrono_literals;

namespace
{

// ---------- 消息构造辅助函数 ----------

sensor_msgs::msg::LaserScan::ConstSharedPtr make_lidar_msg(
  int32_t sec, uint32_t nanosec, const std::string & frame_id, size_t point_count)
{
  auto msg = std::make_shared<sensor_msgs::msg::LaserScan>();
  msg->header.stamp.sec = sec;
  msg->header.stamp.nanosec = nanosec;
  msg->header.frame_id = frame_id;
  msg->angle_min = 0.0f;
  msg->angle_max = 3.14f;
  msg->angle_increment = 3.14f / static_cast<float>(point_count > 1 ? point_count - 1 : 1);
  msg->range_min = 0.1f;
  msg->range_max = 30.0f;
  msg->ranges.assign(point_count, 5.0f);   // 固定测距值 5.0，均在 range_min/max 有效范围内
  return msg;
}

sensor_msgs::msg::Imu::ConstSharedPtr make_imu_msg(
  int32_t sec, uint32_t nanosec, const std::string & frame_id, double accel_x = 1.0)
{
  auto msg = std::make_shared<sensor_msgs::msg::Imu>();
  msg->header.stamp.sec = sec;
  msg->header.stamp.nanosec = nanosec;
  msg->header.frame_id = frame_id;
  msg->linear_acceleration.x = accel_x;
  msg->orientation.w = 1.0;   // orientation_covariance[0] 默认 0（非 -1），视为有效姿态
  return msg;
}

sensor_msgs::msg::Image::ConstSharedPtr make_image_msg(
  int32_t sec, uint32_t nanosec, const std::string & frame_id, uint32_t w = 4, uint32_t h = 2)
{
  auto msg = std::make_shared<sensor_msgs::msg::Image>();
  msg->header.stamp.sec = sec;
  msg->header.stamp.nanosec = nanosec;
  msg->header.frame_id = frame_id;
  msg->width = w;
  msg->height = h;
  msg->encoding = "mono8";
  msg->step = w;
  msg->data.resize(static_cast<size_t>(msg->step) * h, 0);
  return msg;
}

// output_queue 由 worker 线程异步写入，用带超时的轮询代替阻塞 wait_and_pop，
// 避免测试因为处理线程异常而永久挂起。
std::optional<SensorFramePtr> wait_for_frame(
  ThreadSafeQueue<SensorFramePtr> & queue, std::chrono::milliseconds timeout)
{
  const auto deadline = std::chrono::steady_clock::now() + timeout;
  while (std::chrono::steady_clock::now() < deadline) {
    if (auto frame = queue.try_pop()) {
      return frame;
    }
    std::this_thread::sleep_for(5ms);
  }
  return std::nullopt;
}

PipelineConfig make_test_config()
{
  PipelineConfig config;
  config.thread_pool_size = 2;
  config.queue_capacity = 50;
  config.fusion_sync_tolerance_ns = 50LL * 1000000LL;   // 50ms，与 yaml 默认一致
  return config;
}

}  // namespace

// ---------- 用例 1：只发 Lidar，未融合时应只产出该帧本身 ----------
TEST(PipelineTest, LidarOnlyFrame_PassesThrough)
{
  Pipeline pipeline(make_test_config());
  pipeline.start();

  auto msg = make_lidar_msg(1, 0, "lidar_link", 10);
  pipeline.on_lidar(msg);

  auto frame = wait_for_frame(pipeline.output_queue(), 1s);
  ASSERT_TRUE(frame.has_value());
  EXPECT_EQ((*frame)->type, SensorType::LIDAR);

  // 没有先验 IMU 数据，不应触发融合，队列里不应再有第二帧
  auto extra = wait_for_frame(pipeline.output_queue(), 200ms);
  EXPECT_FALSE(extra.has_value());

  pipeline.stop();
}

// ---------- 用例 2：IMU + Lidar 时间对齐，应触发融合，产出 3 帧 ----------
TEST(PipelineTest, FusionProducesExtraFusedFrame)
{
  Pipeline pipeline(make_test_config());
  pipeline.start();

  pipeline.on_imu(make_imu_msg(1, 0, "imu_link"));
  pipeline.on_lidar(make_lidar_msg(1, 10000000, "lidar_link", 5));   // 与 imu 相差 10ms，在容差内

  std::set<SensorType> seen_types;
  for (int i = 0; i < 3; ++i) {
    auto frame = wait_for_frame(pipeline.output_queue(), 1s);
    ASSERT_TRUE(frame.has_value()) << "第 " << (i + 1) << " 帧未在超时内到达";
    seen_types.insert((*frame)->type);
  }

  EXPECT_TRUE(seen_types.count(SensorType::IMU));
  EXPECT_TRUE(seen_types.count(SensorType::LIDAR));
  EXPECT_TRUE(seen_types.count(SensorType::FUSED));

  pipeline.stop();
}

// ---------- 用例 3：统计快照应反映已处理的原始帧数量（不含融合额外产出） ----------
TEST(PipelineTest, StatsSnapshotReflectsProcessedFrames)
{
  Pipeline pipeline(make_test_config());
  pipeline.start();

  pipeline.on_imu(make_imu_msg(2, 0, "imu_link"));
  pipeline.on_camera(make_image_msg(2, 0, "camera_link"));
  pipeline.on_lidar(make_lidar_msg(2, 0, "lidar_link", 5));

  // 等待三帧都流经 output_queue，确保 stats 已完成累加（避免测试时序竞争）
  for (int i = 0; i < 3; ++i) {
    ASSERT_TRUE(wait_for_frame(pipeline.output_queue(), 1s).has_value());
  }
  // 融合命中会额外产出一帧，一并取走避免影响下一个测试
  wait_for_frame(pipeline.output_queue(), 200ms);

  auto snapshot = pipeline.stats_snapshot();
  EXPECT_EQ(snapshot.total_count, 3u);   // imu + camera + lidar，不含 fused 额外帧

  pipeline.stop();
}

// ---------- 用例 4：stop() 应能在有界时间内返回，不会永久卡死 ----------
TEST(PipelineTest, GracefulShutdownDoesNotHang)
{
  Pipeline pipeline(make_test_config());
  pipeline.start();

  auto future = std::async(std::launch::async, [&pipeline] { pipeline.stop(); });
  const auto status = future.wait_for(2s);

  EXPECT_EQ(status, std::future_status::ready) << "pipeline.stop() 超过 2 秒未返回，疑似卡死";
}

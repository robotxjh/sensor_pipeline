#pragma once

#include <cstdint>
#include <memory>
#include <string>
#include <utility>     // 提供std::move 移动语义

#include "sensor_pipeline/sensor_frame.hpp"

namespace sensor_pipeline
{

  // ConverterBase：非模板的公共基类。
  // 存在的意义是让所有 converter（无论处理哪种 ROS 消息类型）都能被统一管理——
  // 比如 pipeline_node 里用 std::vector<std::shared_ptr<ConverterBase>> 存起来，
  // 统一做启用检查、打印 sensor_id、统计转换失败次数等，不用为每种类型写一份重复逻辑。
  // 注意：真正的 convert() 方法不放在这里，因为它的参数类型（PointCloud2/Imu/Image）
  // 因传感器而异，被 ROS2 typed subscription 机制在编译期锁死，无法用运行时多态统一调用。
  class ConverterBase
  {
  public:
    explicit ConverterBase(std::string sensor_id)
    : sensor_id_(std::move(sensor_id))
    {
    }

    virtual ~ConverterBase() = default;
    const std::string & sensor_id() const { return sensor_id_; }

    // 转换失败次数统计，供上层做健康监控（例如 stats_processor 或节点日志）
    uint64_t failed_count() const { return failed_count_; }

  protected:
    void mark_failed() { ++failed_count_; }

    // ROS 时间戳（sec + nanosec）换算为内部统一的纳秒时间戳，三个子类共用。
    static int64_t to_timestamp_ns(int32_t sec, uint32_t nanosec)
    {
      return static_cast<int64_t>(sec) * 1000000000LL + static_cast<int64_t>(nanosec);
    }

    // 创建一个已填好通用元数据的 SensorFrame，子类只需继续填具体 payload 字段。
    SensorFramePtr make_frame(
      SensorType type,
      int64_t timestamp_ns,
      const std::string & frame_id) const
    {
      auto frame = std::make_shared<SensorFrame>();
      frame->type = type;
      frame->timestamp_ns = timestamp_ns;
      frame->frame_id = frame_id;
      frame->sensor_id = sensor_id_;
      return frame;
    }

  private:
    std::string sensor_id_;
    uint64_t failed_count_{0};
  };

  // Converter<RosMsgT>：模板层，在 ConverterBase 之上加上类型安全的 convert() 接口。
  // RosMsgT 由具体子类（LidarConverter 等）指定，convert() 的参数类型在编译期确定，
  // 避免强制类型转换或 std::any 这类运行时开销和潜在的类型错误。
  template <typename RosMsgT>
  class Converter : public ConverterBase
  {
  public:
    using ConverterBase::ConverterBase;

    // 将一条 ROS 消息转换为 SensorFrame。
    // 转换失败（数据格式异常、字段缺失等）时返回 nullptr 并调用 mark_failed()，
    // 调用方（订阅回调）需检查空指针并丢弃/记录日志，不能把无效帧塞进队列。
    virtual SensorFramePtr convert(const typename RosMsgT::ConstSharedPtr & msg) = 0;
  };

}  
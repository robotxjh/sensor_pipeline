#pragma once

#include <sensor_msgs/msg/laser_scan.hpp>

#include "sensor_pipeline/converter.hpp"

namespace sensor_pipeline
{

// 将 sensor_msgs::msg::LaserScan（2D 激光雷达极坐标扫描）转换为内部统一的
// SensorFrame（LidarData）。
//
// 设计说明：本仿真机器人搭载的是 2D 激光雷达（/scan 话题，LaserScan 类型），
// 并非能直接产出 PointCloud2 的 3D 雷达。没有采用"先转 PointCloud2 再走原有
// 逻辑"的方案，是因为 2D 雷达本身没有高度信息，伪造 z=0 的三维点云对下游
// filter_processor 的离群点检测没有实际意义，不如直接按真实数据结构处理。
// x/y 由 range * cos/sin(angle) 换算得到，z 固定为 0。
class LidarConverter : public Converter<sensor_msgs::msg::LaserScan>
{
public:
  using Converter::Converter;

  SensorFramePtr convert(
    const sensor_msgs::msg::LaserScan::ConstSharedPtr & msg) override;
};

}  // namespace sensor_pipeline

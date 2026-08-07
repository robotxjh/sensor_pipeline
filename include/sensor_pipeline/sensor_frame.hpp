#pragma once

#include <cstdint>
#include <memory>
#include <string>
#include <variant>
#include <vector>

namespace sensor_pipeline
{
    // 传感器类型标识
    enum class SensorType : uint8_t
    {
        LIDAR,
        IMU,
        CAMERA,
        FUSED   // 经 fusion_processor 处理后产生的帧
    };
    
    // 各类型具体数据
    // 不依赖 ROS 消息类型 / PCL / OpenCV，便于 pipeline 层脱离 ROS 做单元测试。
    // 由对应 converter 负责从 ROS 消息解析填充。

    // 雷达点云：展开成一维数组，每个点占 fields_per_point 个 float
    struct LidarData
    {
        std::vector<float> points;        // 排列: x0,y0,z0,(i0), x1,y1,z1,(i1), ...
        uint32_t point_count{0};
        uint8_t fields_per_point{4};      // 含 intensity （强度）为 4，否则为 3，harmonic用的gpu_lidar含强度
    };

    // IMU 数据
    struct ImuData
    {
        double linear_acceleration[3]{0.0, 0.0, 0.0}; // 线性加速度
        double angular_velocity[3]{0.0, 0.0, 0.0};
        double orientation[4]{0.0, 0.0, 0.0, 1.0};   // 四元数 x,y,z,w
    };

    // 相机图像
    struct CameraData
    {
        std::vector<uint8_t> image_data;
        uint32_t width{0};
        uint32_t height{0};
        std::string encoding;   // 与 sensor_msgs::msg::Image::encoding 对齐，如 "bgr8"、"mono8"
    };

    // 融合后的输出数据（fusion_processor 产出）
    struct FusedData
    {
        double position[3]{0.0, 0.0, 0.0};           // 融合后位置
        double orientation[4]{0.0, 0.0, 0.0, 1.0};   // 融合后姿态（四元数 x,y,z,w）
        double confidence{0.0};                      // 融合置信度 [0,1]
        std::vector<std::string> source_sensor_ids;  // 本次融合参与的传感器来源
    };
    
    // 统一数据帧：SensorFrame
    // pipeline 各阶段（converter -> queue -> processor -> processor_worker -> node）
    // 都以此结构体为流转单位
     
    struct SensorFrame
    {
        // ---------- 通用元数据 ----------
        SensorType type{SensorType::LIDAR};//默认用lidar
        int64_t timestamp_ns{0};        // 纳秒时间戳，不依赖 rclcpp::Time
        std::string frame_id;           // 坐标系名，如 "lidar_link"
        std::string sensor_id;          // 传感器标识，如 "lidar_front"，用于区分同类型多传感器

        // ---------- 具体数据 ----------
        std::variant<LidarData, ImuData, CameraData, FusedData> payload;

        // ---------- 处理阶段状态标记（供 pipeline 各阶段读写） ----------
        bool is_filtered{false};
        bool is_fused{false};

        // ---------- 便捷方法 ----------
        bool is_type(SensorType t) const { return type == t; }
    };

    // 队列/线程池中统一用智能指针传递，避免大数据（点云/图像）被反复拷贝
    using SensorFramePtr = std::shared_ptr<SensorFrame>;      //using C++11 关键字，用于创建类型别名

}  
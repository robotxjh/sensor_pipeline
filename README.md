# sensor_pipeline

一个模块化的多传感器数据转换、处理与融合流水线，基于 ROS 2 (C++17) 开发，
对接 Gazebo 仿真环境，实时处理 Lidar / IMU / Camera 三路传感器数据并输出融合结果。

## 特性

- **转换层（Converter）**：将 ROS 消息（`LaserScan` / `Imu` / `Image`）统一转换为内部数据结构 `SensorFrame`
- **处理层（Processor）**：责任链模式的滤波（离群点检测）、多传感器时间对齐融合、吞吐统计
- **通用线程池（ProcessorWorker）**：处理阶段完全脱离 ROS 执行器，独立并发调度
- **编排层（Pipeline）**：串联转换 → 处理 → 线程池，核心逻辑不依赖 `rclcpp` 运行时，可用纯 gtest 单元测试
- **ROS2 节点封装（PipelineNode）**：订阅话题、加载参数、发布融合结果、周期性统计日志

## 架构

```
Gazebo 仿真
│ /scan (LaserScan) /imu (Imu) /camera/image_raw (Image)
▼
Converter 层 (ConverterBase 多态管理 + Converter<RosMsgT> 类型安全转换)
│ 统一转换为 SensorFrame (shared_ptr 传递，variant 承载不同 payload)
▼
ThreadSafeQueue
▼
ProcessorWorker (通用线程池)
│ 责任链: FilterProcessor -> FusionProcessor -> StatsProcessor
│ （均继承 Processor 抽象基类，process() 虚函数动态分发）
▼
ThreadSafeQueue (output)
▼
PipelineNode
│ 只发布 FUSED 类型帧
▼
/sensor_pipeline/fused_output (geometry_msgs/PoseStamped)

```

## 技术要点

- **多态**：`Processor` / `ConverterBase` 抽象基类，`pipeline`/`processor_worker` 通过基类指针统一调度具体实现，编译期不知道具体类型
- **智能指针**：`SensorFramePtr`（`shared_ptr<SensorFrame>`）贯穿全流程，避免点云/图像等大数据被反复拷贝
- **STL**：`std::variant`（多类型 payload）、`std::deque`/`std::optional`（线程安全队列）、`std::unordered_map` 等
- **多线程**：通用线程池 + `std::mutex`/`std::atomic`/`std::condition_variable`，支持优雅关闭（`shutdown()` 唤醒所有阻塞线程）
- **多进程**：ROS2 节点独立进程运行，通过话题与仿真进程通信

## 依赖

- ROS 2 Jazzy（Ubuntu 24.04）
- `rclcpp` / `sensor_msgs` / `std_msgs` / `geometry_msgs`
- `ament_cmake_gtest`（单元测试）

## 编译

```bash
cd ~/my_robot_ws
colcon build --packages-select sensor_pipeline
```

## 测试

```bash
colcon test --packages-select sensor_pipeline
colcon test-result --verbose
```

核心逻辑层（`Pipeline` 及以下）完全不依赖 `rclcpp::init()`，可脱离 ROS 运行时用纯 gtest 验证，
见 `test/test_pipeline.cpp`、`test/test_converter.cpp`、`test/test_thread_safe_queue.cpp`。

## 运行

先启动仿真环境（另一个独立仓库 / 工作区内的机器人仿真包）：

```bash
source install/setup.bash
ros2 launch robot_bringup robot.launch.py
```

再启动本节点：

```bash
source install/setup.bash
ros2 launch sensor_pipeline pipeline_with_gazebo.launch.py
```

验证融合结果：

```bash
ros2 topic echo /sensor_pipeline/fused_output
```

## 参数配置

见 `config/pipeline_params.yaml`，包括话题名、队列容量、线程池大小、滤波/融合/统计各阶段开关及阈值。
针对特定仿真环境的话题名差异（如本项目对接的仿真环境雷达话题为 `/scan` 而非默认的 `/lidar/points`），
通过 `launch/pipeline_with_gazebo.launch.py` 里的 `remappings` 处理，不修改 yaml 里的通用默认值。

---

## 踩坑记录

开发过程中遇到的几个问题，记录下来避免以后重复踩坑。

### 1. 参数类型不匹配导致节点启动即崩溃

**现象**：`ros2 launch` 后立即抛出 `InvalidParameterTypeException`。

**原因**：`pipeline_params.yaml` 里 `sync_time_tolerance_ms: 50`（无小数点）被 YAML 解析为整数，
但代码里用 `declare_parameter<double>(...)` 读取，要求浮点类型，ROS2 参数系统不会做隐式类型转换。

**修复**：yaml 里凡是代码按 `double` 读取的参数，必须写成带小数点的形式（`50.0` 而非 `50`）。

### 2. 同一参数被 `declare_parameter` 声明了两次

**现象**：`ros2 run` 直接抛出 `ParameterAlreadyDeclaredException` 崩溃。

**原因**：`enable_stats` 在 `load_config()` 和构造函数里分别被 `declare_parameter` 了一次，
ROS2 不允许同一参数名被声明两次。

**修复**：只在 `load_config()` 里声明一次，构造函数其余位置直接复用已读取的 `config` 字段。

### 3. 仿真雷达是 2D（LaserScan），并非最初假设的 3D 点云（PointCloud2）

**现象**：`lidar_converter` 最初按 `sensor_msgs::msg::PointCloud2` 设计，但真实仿真环境的雷达话题
`/scan` 实际类型是 `sensor_msgs::msg::LaserScan`。

**排查方法**：`ros2 topic list -t` 核对真实话题名与消息类型，而非凭经验假设。

**修复**：改造 `LidarConverter` 直接接收 `LaserScan`，用极坐标公式（`x = range*cos(angle)`,
`y = range*sin(angle)`, `z = 0`）换算为内部统一的点数据，同时过滤 `inf`/`nan` 等无效测距值。
没有采用"先转 PointCloud2 再复用原逻辑"的方案，因为 2D 雷达伪造 z=0 的三维点云没有实际意义。

### 4. `FilterProcessor` 在低方差稳定信号下的自我锁死 bug（最隐蔽的一个）

**现象**：节点运行几秒后，`imu_main`/`lidar_front` 的统计帧数突然停止增长并永久卡死，
但 `camera_front` 完全正常；`/sensor_pipeline/fused_output` 始终没有任何输出。

**排查过程**：
1. 先确认仿真本身话题发布频率正常（`ros2 topic hz /scan` `/imu`），排除数据源问题
2. 加诊断日志逐层排查（fusion → processor_worker → pipeline_node），发现融合逻辑本身其实一直在正常触发
3. 最终定位到 `FilterProcessor::is_outlier()` 的离群点检测逻辑

**根因**：离群点判定使用滑动窗口的标准差 `stddev`。当传感器信号高度稳定（如静止 IMU 的重力读数、
静态场景雷达测距）时，`stddev` 会非常接近 0，代码此时改用一个极小的绝对阈值（`1e-9`）判断，
而浮点数计算天然存在的第 6~15 位小数抖动几乎必然超过这个阈值，导致新数据被误判为离群点而拒绝。
更严重的是，只有被接受的数据才会更新滑动窗口，一旦误判开始，窗口永久冻结，后续所有数据都拿同一份
过时基线比较，**永久**被拒绝——表现上很像死锁或数据断流，实际是纯逻辑问题，与线程/锁完全无关。

**修复**：`stddev` 低于阈值时应视为"信号高度稳定，不是离群点"直接放行，而不是套用绝对阈值继续判定。

**经验总结**：
- 离群点检测一类的统计算法，一定要考虑"方差趋近于 0"这种边界情况
- 这类 bug 用随机测试数据很难触发，恰恰是接入真实环境后才暴露，说明"边写边测"之外，
  真实环境联调这一步不能省
- 排查多线程程序里的"数据卡住"现象时，不要一开始就假设是锁或竞态问题——先用诊断日志理清
  数据实际流经了哪些环节、在哪一步被拦下，再决定往哪个方向深挖
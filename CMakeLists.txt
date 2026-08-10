cmake_minimum_required(VERSION 3.8)
project(sensor_pipeline)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic -Wno-unused-parameter)
endif()

# 设置 C++ 标准
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# 寻找依赖包
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)

# 如果后续代码涉及坐标变换，请取消下面几行的注释
# find_package(tf2 REQUIRED)
# find_package(tf2_ros REQUIRED)
# find_package(tf2_geometry_msgs REQUIRED)

# ==========================================
# 1. 核心库目标 (Library)
# sensor_frame / thread_safe_queue / processor 为纯头文件实现，无对应 .cpp
# ==========================================
add_library(${PROJECT_NAME}
  src/converter.cpp
  src/lidar_converter.cpp
  src/imu_converter.cpp
  src/camera_converter.cpp
  src/filter_processor.cpp
  src/fusion_processor.cpp
  src/stats_processor.cpp
  src/processor_worker.cpp
  src/pipeline.cpp
  src/pipeline_node.cpp
)

# 导出头文件包含路径
target_include_directories(${PROJECT_NAME} PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

# 链接 ROS 2 依赖库
ament_target_dependencies(${PROJECT_NAME}
  rclcpp
  sensor_msgs
  std_msgs
  geometry_msgs
  # tf2
  # tf2_ros
  # tf2_geometry_msgs
)

# ==========================================
# 2. 节点可执行文件 (Executable)
# main() 入口放在 pipeline_node_main.cpp，避免与库里的 pipeline_node.cpp 重复编译
# ==========================================
add_executable(pipeline_main src/pipeline_node_main.cpp)
target_link_libraries(pipeline_main ${PROJECT_NAME})
ament_target_dependencies(pipeline_main
  rclcpp
  sensor_msgs
  std_msgs
  geometry_msgs
)

# ==========================================
# 3. 安装规则 (Install)
# ==========================================
install(
  DIRECTORY include/${PROJECT_NAME}/
  DESTINATION include/${PROJECT_NAME}
)

install(
  TARGETS ${PROJECT_NAME} pipeline_main
  EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION lib/${PROJECT_NAME}
)

install(
  DIRECTORY launch config
  DESTINATION share/${PROJECT_NAME}
)

# ==========================================
# 4. 单元测试 (Testing)
# ==========================================
if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)

  # 测试线程安全队列
  ament_add_gtest(test_thread_safe_queue test/test_thread_safe_queue.cpp)
  target_link_libraries(test_thread_safe_queue ${PROJECT_NAME})
  ament_target_dependencies(test_thread_safe_queue rclcpp)

  # 测试编排层 pipeline
  ament_add_gtest(test_pipeline test/test_pipeline.cpp)
  target_link_libraries(test_pipeline ${PROJECT_NAME})
  ament_target_dependencies(test_pipeline rclcpp sensor_msgs)

  # 测试转换器 converter
  ament_add_gtest(test_converter test/test_converter.cpp)
  target_link_libraries(test_converter ${PROJECT_NAME})
  ament_target_dependencies(test_converter rclcpp sensor_msgs)
endif()

# ==========================================
# 5. 导出目标（供其他包 find_package 使用）
# ==========================================
ament_export_targets(export_${PROJECT_NAME})
ament_export_dependencies(rclcpp sensor_msgs std_msgs)

ament_package()

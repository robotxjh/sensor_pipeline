#include <rclcpp/rclcpp.hpp>

#include "sensor_pipeline/pipeline_node.hpp"

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<sensor_pipeline::PipelineNode>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}

#include "rclcpp/executors.hpp" // Añade este include
#include "rover_slam_ros2_wrapper/rover_slam_node.hpp"

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<RoverSlamNode>();
  
  // Usamos un executor multihilo
  rclcpp::executors::MultiThreadedExecutor executor;
  executor.add_node(node);
  executor.spin();
  
  rclcpp::shutdown();
  return 0;
}
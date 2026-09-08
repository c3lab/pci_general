#include <rclcpp/rclcpp.hpp>
#include "pci_general/pci_general.h"
#include "planner_control_interface/planner_control_interface.h"

int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<rclcpp::Node>("pci_general_ros_node");
  std::shared_ptr<explorer::PCIManager> pci_manager =
      std::make_shared<explorer::PCIGeneral>(node.get());
  explorer::PlannerControlInterface interface(node.get(), pci_manager);

  // The ROS 1 node never reached ros::spin(): the PlannerControlInterface
  // constructor ended in an infinite run() loop that pumped callbacks with
  // ros::spinOnce().  Here run() is a timer in the PCIManager's mutually
  // exclusive group, together with every subscription, service server and the
  // 20 Hz execution timer, so those stay serialised exactly as they were.  The
  // extra threads exist only to deliver service-client responses (a reentrant
  // group of their own) while a callback of the main group blocks waiting for
  // one -- the ROS 1 code made 17 such synchronous calls.
  rclcpp::executors::MultiThreadedExecutor executor(rclcpp::ExecutorOptions(), 4);
  executor.add_node(node);
  executor.spin();

  rclcpp::shutdown();
  return 0;
}

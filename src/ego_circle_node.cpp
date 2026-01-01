#include <egocircle/ego_circle.h>

int main(int argc, char **argv)
{
  std::string name= "egocircle_node";
  rclcpp::init(argc, argv);
  auto node = std::make_shared<rclcpp::Node>(name);
  
  RCLCPP_INFO_STREAM(node->get_logger(), "Starting egocircle node...");
  ego_circle::EgoCircleROS circle_wrapper(node);
  circle_wrapper.init();
  
  ego_circle::EgoCircle& circle = circle_wrapper.ego_circle_;
  
  rclcpp::spin(node);
}

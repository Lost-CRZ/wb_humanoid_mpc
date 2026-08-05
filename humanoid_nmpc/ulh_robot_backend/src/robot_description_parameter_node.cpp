#include <rclcpp/rclcpp.hpp>

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);

  rclcpp::NodeOptions options;
  options.automatically_declare_parameters_from_overrides(true);
  const auto node = std::make_shared<rclcpp::Node>("robot_description_parameters", options);

  RCLCPP_INFO(
    node->get_logger(),
    "Robot descriptions are available as node parameters on /%s",
    node->get_name());

  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}

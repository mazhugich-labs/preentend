#include <memory>
#include <rclcpp/rclcpp.hpp>
#include "collision_voxels.hpp"

namespace preentend_perception
{
class CollisionVoxelsService : public rclcpp::Node
{
  using Service = srv::CollisionVoxels;
public:
  CollisionVoxelsService() : Node("service_collision_voxels")
  {
    group_ = create_callback_group(rclcpp::CallbackGroupType::Reentrant);
    service_ = create_service<Service>("service_collision_voxels",
      [](Service::Request::SharedPtr request, Service::Response::SharedPtr response) {
        try {
          collision_voxels(*request, *response);
        } catch (const std::exception & error) {
          // A failure never returns a partially constructed map.
          *response = Service::Response();
          response->message = error.what();
        }
      }, rclcpp::ServicesQoS(), group_);
  }
private:
  rclcpp::CallbackGroup::SharedPtr group_;
  rclcpp::Service<Service>::SharedPtr service_;
};
}  // namespace preentend_perception

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<preentend_perception::CollisionVoxelsService>();
  rclcpp::executors::MultiThreadedExecutor executor(rclcpp::ExecutorOptions(), 2);
  executor.add_node(node);
  executor.spin();
  rclcpp::shutdown();
  return 0;
}

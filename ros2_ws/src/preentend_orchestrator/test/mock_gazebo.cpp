// Independent Gazebo Transport peer; no simulation or user world is touched.
#include <gz/transport/Node.hh>
#include <gz/msgs/empty.pb.h>
#include <gz/msgs/scene.pb.h>
#include <gz/msgs/entity_factory.pb.h>
#include <gz/msgs/entity.pb.h>
#include <gz/msgs/boolean.pb.h>
#include <fstream>
#include <mutex>
#include <set>
#include <thread>
#include <chrono>

int main(int argc, char** argv)
{
  if (argc != 3) return 1;
  gz::transport::Node node;
  std::mutex mutex;
  std::set<std::string> cars;
  std::ofstream log(argv[2]);
  std::string prefix = "/world/" + std::string(argv[1]);
  std::function<bool(const gz::msgs::Empty&, gz::msgs::Scene&)> scene =
    [&](const auto&, auto& response) {
      std::lock_guard<std::mutex> guard(mutex);
      for (const auto& car : cars) response.add_model()->set_name(car);
      return true;
    };
  std::function<bool(const gz::msgs::EntityFactory&, gz::msgs::Boolean&)> create =
    [&](const auto& request, auto& response) {
      std::lock_guard<std::mutex> guard(mutex);
      response.set_data(!request.allow_renaming() && cars.insert(request.name()).second);
      log << "create " << request.name() << " " << request.pose().position().x() << " "
          << request.pose().position().y() << " " << request.pose().position().z() << "\n" << std::flush;
      return true;
    };
  std::function<bool(const gz::msgs::Entity&, gz::msgs::Boolean&)> remove =
    [&](const auto& request, auto& response) {
      std::lock_guard<std::mutex> guard(mutex);
      cars.erase(request.name());
      response.set_data(true);
      log << "remove " << request.name() << "\n" << std::flush;
      return true;
    };
  if (!node.Advertise(prefix + "/scene/info", scene) ||
      !node.Advertise(prefix + "/create", create) || !node.Advertise(prefix + "/remove", remove)) return 2;
  while (true) std::this_thread::sleep_for(std::chrono::seconds(1));
}

#include <fstream>
#include <iostream>
#include <iterator>
#include <memory>
#include <stdexcept>
#include <octomap/OcTree.h>
#include <octomap_msgs/conversions.h>

int main(int argc, char **argv)
{
  try {
    if (argc < 4 || (argc - 4) % 3 != 0) {throw std::invalid_argument("file resolution binary [x y z ...]");}
    octomap_msgs::msg::Octomap message;
    message.id = "OcTree";
    message.binary = std::string(argv[3]) == "1";
    message.resolution = std::stod(argv[2]);
    std::ifstream input(argv[1], std::ios::binary);
    message.data.assign(std::istreambuf_iterator<char>(input), std::istreambuf_iterator<char>());
    std::unique_ptr<octomap::AbstractOcTree> abstract(octomap_msgs::msgToMap(message));
    const auto *tree = dynamic_cast<octomap::OcTree *>(abstract.get());
    if (!tree) {throw std::runtime_error("Expected OcTree");}
    size_t occupied = 0, free = 0;
    for (auto it = tree->begin_leafs(); it != tree->end_leafs(); ++it) {
      if (tree->isNodeOccupied(*it)) {++occupied;} else {++free;}
    }
    std::cout << "{\"occupied\":" << occupied << ",\"free\":" << free << ",\"samples\":[";
    for (int i = 4; i < argc; i += 3) {
      if (i > 4) {std::cout << ',';}
      const auto *node = tree->search(std::stod(argv[i]), std::stod(argv[i + 1]), std::stod(argv[i + 2]));
      std::cout << (node ? (tree->isNodeOccupied(node) ? 1 : 0) : -1);
    }
    std::cout << "]}\n";
  } catch (const std::exception &error) {std::cerr << error.what() << '\n'; return 1;}
  return 0;
}

// Test-only adapter for backend libraries. No ROS service or installed executable.
#include <filesystem>
#include <iostream>
#include <memory>
#include <string>
#include <unistd.h>
#include <pluginlib/class_loader.hpp>
#include <rclcpp/rclcpp.hpp>
#include "surface_reconstruction/cloud_input.hpp"
#include "surface_reconstruction/mesh_extraction.hpp"
#include "preentend_perception/surface_reconstruction.hpp"

int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);
  std::filesystem::path temporary;
  int status = 0;
  try {
    auto node = std::make_shared<rclcpp::Node>("surface_reconstruction_probe");
    const auto plugin = node->declare_parameter<std::string>("algorithm_plugin", "preentend_perception/CgalAlphaWrapping");
    const auto input_file = node->declare_parameter<std::string>("input_file", "");
    const auto output_file = node->declare_parameter<std::string>("output_file", "");
    const bool validate_only = node->declare_parameter<bool>("validate_only", true);
    pluginlib::ClassLoader<preentend_perception::SurfaceReconstruction> loader(
      "preentend_perception", "preentend_perception::SurfaceReconstruction");
    auto algorithm = loader.createSharedInstance(plugin);
    algorithm->configure(*node, "algorithm");
    if (!validate_only) {
      const auto input = preentend_perception::cloud_input::read_input(input_file);
      auto result = algorithm->reconstruct(input.points);
      preentend_perception::mesh_extraction::Mesh mesh{
        std::move(result.vertices), std::move(result.triangles), input.frame};
      auto pattern = (std::filesystem::path(output_file).parent_path() / ".algorithm-XXXXXX").string();
      const int descriptor = mkstemp(pattern.data());
      if (descriptor < 0) {throw std::runtime_error("Cannot create temporary backend mesh");}
      close(descriptor);
      temporary = pattern;
      preentend_perception::mesh_extraction::write_ply(temporary, mesh, "", "source_cloud");
      std::filesystem::rename(temporary, output_file);
      temporary.clear();
      std::cout << plugin << ": " << input.points.size() << " finite points, " << mesh.vertices.size()
        << " vertices, " << mesh.triangles.size() << " triangles\n";
    }
  } catch (const std::exception &error) {
    RCLCPP_ERROR(rclcpp::get_logger("surface_reconstruction_probe"), "%s", error.what());
    status = 1;
  }
  if (!temporary.empty()) {
    std::error_code ignored;
    std::filesystem::remove(temporary, ignored);
  }
  rclcpp::shutdown();
  return status;
}

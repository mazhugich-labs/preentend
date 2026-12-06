#include "custom_perception/processing_stage.hpp"
#include "custom_perception/plugin_options.hpp"

#include <cerrno>
#include <cmath>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <limits>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

#include <fcntl.h>
#include <spawn.h>
#include <sys/wait.h>
#include <unistd.h>

#include <ament_index_cpp/get_package_prefix.hpp>
#include <pcl/io/ply_io.h>
#include <pluginlib/class_list_macros.hpp>

extern char ** environ;

namespace custom_perception
{
namespace
{
class TemporaryFile
{
public:
  TemporaryFile(const std::filesystem::path & directory, const std::string & prefix)
  {
    const auto pattern = (directory / (prefix + "XXXXXX")).string();
    std::vector<char> buffer(pattern.begin(), pattern.end());
    buffer.push_back('\0');
    const int fd = mkstemp(buffer.data());
    if (fd < 0) {
      throw std::runtime_error("Failed to create temporary file: " + std::string(std::strerror(errno)));
    }
    close(fd);
    path_ = buffer.data();
  }
  ~TemporaryFile()
  {
    std::error_code error;
    std::filesystem::remove(path_, error);
  }
  const std::filesystem::path & path() const {return path_;}
private:
  std::filesystem::path path_;
};

double voxel_option(const YAML::Node & options)
{
  validate_option_names(options,
    {"voxel_m", "base_quantile", "floor_height", "contact_quantile", "polish_limit_m", "fairing_bandwidth_m"});
  if (!options || !options.IsMap() || !options["voxel_m"]) {
    throw std::invalid_argument("Membrane requires voxel_m in metres");
  }
  const double value = options["voxel_m"].as<double>();
  if (!std::isfinite(value) || value <= 0.0) {
    throw std::invalid_argument("Membrane voxel_m must be positive and finite");
  }
  for (const char * name : {"base_quantile", "contact_quantile"}) {
    if (options[name]) {
      const double quantile = options[name].as<double>();
      if (!std::isfinite(quantile) || quantile < 0.0 || quantile > 1.0) {
        throw std::invalid_argument(std::string(name) + " must be finite and between 0 and 1");
      }
    }
  }
  if (options["base_quantile"] && options["floor_height"]) {
    throw std::invalid_argument("Specify base_quantile or floor_height, not both");
  }
  if (options["floor_height"] && !std::isfinite(options["floor_height"].as<double>())) {
    throw std::invalid_argument("floor_height must be finite");
  }
  if (options["polish_limit_m"]) {
    const double limit = options["polish_limit_m"].as<double>();
    if (!std::isfinite(limit) || limit < 0.0) {
      throw std::invalid_argument("polish_limit_m must be finite and non-negative");
    }
  }
  if (options["fairing_bandwidth_m"]) {
    const double bandwidth = options["fairing_bandwidth_m"].as<double>();
    if (!std::isfinite(bandwidth) || bandwidth <= 0.0) {
      throw std::invalid_argument("fairing_bandwidth_m must be finite and positive");
    }
  }
  return value;
}

std::string read_error(const std::filesystem::path & path)
{
  std::ifstream stream(path);
  std::ostringstream result;
  result << stream.rdbuf();
  auto message = result.str();
  while (!message.empty() && (message.back() == '\n' || message.back() == '\r')) {
    message.pop_back();
  }
  return message;
}
}  // namespace

class MembraneStage : public ProcessingStage
{
public:
  DataKind input_kind() const override {return DataKind::cloud;}
  DataKind output_kind() const override {return DataKind::mesh;}
  bool accepts_input(DataKind kind) const override
  {
    return kind == DataKind::cloud || kind == DataKind::cloud_with_normals;
  }
  void validate(const YAML::Node & options) const override {(void)voxel_option(options);}

  void run(ProcessingData & data, const YAML::Node & options, const std::string & name) override
  {
    const double voxel_m = voxel_option(options);
    const bool with_normals = data.current_kind == DataKind::cloud_with_normals;
    if ((with_normals && (!data.normals || data.normals->empty())) ||
      (!with_normals && (!data.cloud || data.cloud->empty())))
    {
      throw std::invalid_argument("Membrane input cloud is empty");
    }
    TemporaryFile input(data.output_directory, ".membrane_cloud_");
    TemporaryFile error_file(data.output_directory, ".membrane_error_");
    TemporaryFile options_file(data.output_directory, ".membrane_options_");
    {
      std::ofstream stream(options_file.path(), std::ios::trunc);
      if (!stream) {throw std::runtime_error("Failed to open temporary membrane options");}
      stream << options;
      if (!stream) {throw std::runtime_error("Failed to write temporary membrane options");}
    }
    {
      std::ofstream stream(input.path(), std::ios::binary | std::ios::trunc);
      if (!stream) {throw std::runtime_error("Failed to open temporary membrane input");}
      auto write_xyz = [&stream](const auto & points) {
        for (const auto & point : points) {
          const float xyz[] = {point.x, point.y, point.z};
          stream.write(reinterpret_cast<const char *>(xyz), sizeof(xyz));
        }
      };
      if (with_normals) {write_xyz(*data.normals);} else {write_xyz(*data.cloud);}
      if (!stream) {throw std::runtime_error("Failed to write temporary membrane input");}
    }

    const auto helper = std::filesystem::path(
      ament_index_cpp::get_package_prefix("custom_perception")) /
      "lib/custom_perception/membrane_reconstruct";
    const auto mesh_path = data.output_directory / (name + ".ply");
    std::ostringstream number;
    number << std::setprecision(std::numeric_limits<double>::max_digits10) << voxel_m;
    std::string helper_arg = helper.string();
    std::string input_arg = input.path().string();
    std::string output_arg = mesh_path.string();
    std::string voxel_arg = number.str();
    std::string options_flag = "--options";
    std::string options_arg = options_file.path().string();
    char * args[] = {helper_arg.data(), input_arg.data(), output_arg.data(), voxel_arg.data(),
      options_flag.data(), options_arg.data(), nullptr};

    posix_spawn_file_actions_t actions;
    int result = posix_spawn_file_actions_init(&actions);
    if (result != 0) {
      throw std::runtime_error("Cannot initialize membrane process: " + std::string(std::strerror(result)));
    }
    result = posix_spawn_file_actions_addopen(
      &actions, STDERR_FILENO, error_file.path().c_str(), O_WRONLY | O_TRUNC, 0600);
    if (result != 0) {
      posix_spawn_file_actions_destroy(&actions);
      throw std::runtime_error("Cannot redirect membrane errors: " + std::string(std::strerror(result)));
    }
    pid_t pid;
    result = posix_spawn(&pid, helper_arg.c_str(), &actions, nullptr, args, environ);
    posix_spawn_file_actions_destroy(&actions);
    if (result != 0) {
      throw std::runtime_error("Cannot start membrane reconstruction: " + std::string(std::strerror(result)));
    }
    int status;
    while (waitpid(pid, &status, 0) < 0) {
      if (errno != EINTR) {
        throw std::runtime_error("Cannot wait for membrane reconstruction: " + std::string(std::strerror(errno)));
      }
    }
    if (!WIFEXITED(status) || WEXITSTATUS(status) != 0) {
      auto message = read_error(error_file.path());
      if (message.empty()) {
        message = WIFSIGNALED(status) ? "terminated by signal " + std::to_string(WTERMSIG(status)) :
          "exited with status " + std::to_string(WEXITSTATUS(status));
      }
      throw std::runtime_error("Membrane reconstruction failed: " + message);
    }
    if (pcl::io::loadPLYFile(mesh_path.string(), data.mesh) != 0 || data.mesh.polygons.empty()) {
      throw std::runtime_error("Could not load reconstructed membrane mesh");
    }
  }
};
}  // namespace custom_perception

PLUGINLIB_EXPORT_CLASS(custom_perception::MembraneStage, custom_perception::ProcessingStage)

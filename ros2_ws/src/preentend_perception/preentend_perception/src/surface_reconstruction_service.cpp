#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <filesystem>
#include <limits>
#include <memory>
#include <regex>
#include <stdexcept>
#include <string>
#include <vector>
#include <unistd.h>

#include <openvdb/openvdb.h>
#include <pluginlib/class_loader.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rcl_interfaces/msg/parameter_descriptor.hpp>
#include <rcl_interfaces/msg/set_parameters_result.hpp>
#include "surface_reconstruction/cloud_input.hpp"
#include "surface_reconstruction/sdf_smoothing.hpp"
#include "surface_reconstruction/signed_distance.hpp"
#include "surface_reconstruction/mesh_extraction.hpp"
#include "preentend_perception/surface_reconstruction.hpp"
#include "preentend_perception/srv/surface_reconstruction.hpp"

namespace preentend_perception
{
namespace fs = std::filesystem;
namespace
{
struct WorkDirectory
{
  explicit WorkDirectory(const fs::path &directory)
  {
    auto pattern = (directory / ".surface-reconstruction-XXXXXX").string();
    if (!mkdtemp(pattern.data())) {
      throw std::runtime_error("Cannot create private pipeline work directory");
    }
    path = pattern;
  }
  ~WorkDirectory()
  {
    std::error_code ignored;
    fs::remove_all(path, ignored);
  }
  WorkDirectory(const WorkDirectory &) = delete;
  WorkDirectory &operator=(const WorkDirectory &) = delete;
  fs::path path;
};
}  // namespace

class SurfaceReconstructionService : public rclcpp::Node
{
public:
  SurfaceReconstructionService() : Node("surface_reconstruction_service"),
    loader_("preentend_perception", "preentend_perception::SurfaceReconstruction")
  {
    rcl_interfaces::msg::ParameterDescriptor startup;
    startup.read_only = true;
    auto folder = declare_parameter<std::string>("jobs_folder", "~/preentend_jobs", startup);
    if (folder.empty()) {throw std::invalid_argument("jobs_folder must not be empty");}
    if (folder.rfind("~/", 0) == 0) {
      const auto *home = std::getenv("HOME");
      if (!home) {throw std::invalid_argument("Cannot expand jobs_folder: HOME is unset");}
      folder = std::string(home) + folder.substr(1);
    }
    jobs_folder_ = fs::weakly_canonical(fs::absolute(folder));
    output_filename_ = declare_parameter<std::string>("output_filename", "mesh.ply", startup);
    if (!std::regex_match(output_filename_, std::regex("[A-Za-z0-9_-][A-Za-z0-9_.-]*\\.ply"))) {
      throw std::invalid_argument("output_filename must be a single nonhidden filename ending in .ply");
    }
    auto positive = [&](const std::string &name, double initial) {
        const auto value = declare_parameter<double>(name, initial, startup);
        if (!std::isfinite(value) || value <= 0. || value > std::numeric_limits<float>::max() ||
            static_cast<float>(value) == 0.f) {
          throw std::invalid_argument(name + " must be positive, finite, and representable as float");
        }
        return value;
      };
    sdf_.voxel_size = positive("sdf.voxel_size", .05);
    sdf_.exterior_band_width = positive("sdf.exterior_band_width", 3.);
    sdf_.interior_band_width = positive("sdf.interior_band_width", 3.);
    smoothing_.algorithm = declare_parameter<std::string>("smoothing.algorithm", "mean_curvature", startup);
    if (smoothing_.algorithm != "mean_curvature" && smoothing_.algorithm != "laplacian" &&
        smoothing_.algorithm != "gaussian") {
      throw std::invalid_argument("smoothing.algorithm must be mean_curvature, laplacian, or gaussian");
    }
    auto integer = [&](const std::string &name, int64_t initial, int64_t maximum) {
        const auto value = declare_parameter<int64_t>(name, initial, startup);
        if (value < 1 || value > maximum) {
          throw std::invalid_argument(name + " must be in [1, " + std::to_string(maximum) + "]");
        }
        return value;
      };
    smoothing_.iterations = static_cast<int>(integer("smoothing.iterations", 5, 1000));
    smoothing_.kernel_width = static_cast<int>(integer("smoothing.kernel_width", 1, 8));
    smoothing_.grid_name = "sdf";
    smoothing_.max_active_voxels = integer("max_active_voxels", 20000000, INT64_MAX);
    const int minimum_band = smoothing_.algorithm == "gaussian" ?
      std::max(3, smoothing_.kernel_width + 1) : 3;
    for (double width : {sdf_.exterior_band_width, sdf_.interior_band_width}) {
      if (width < minimum_band || !std::isfinite(width * sdf_.voxel_size) ||
          width * sdf_.voxel_size > std::numeric_limits<float>::max()) {
        throw std::invalid_argument("sdf band widths must be at least " + std::to_string(minimum_band) +
          " voxels and their world distances must be representable as float");
      }
    }
    meshing_.isovalue = declare_parameter<double>("meshing.isovalue", 0., startup);
    meshing_.adaptivity = declare_parameter<double>("meshing.adaptivity", 0., startup);
    meshing_.grid_name = "sdf";
    meshing_.max_active_voxels = smoothing_.max_active_voxels;
    if (!std::isfinite(meshing_.isovalue) ||
        meshing_.isovalue <= -sdf_.interior_band_width * sdf_.voxel_size ||
        meshing_.isovalue >= sdf_.exterior_band_width * sdf_.voxel_size) {
      throw std::invalid_argument("meshing.isovalue must be finite and strictly inside the SDF band");
    }
    if (!std::isfinite(meshing_.adaptivity) || meshing_.adaptivity < 0. || meshing_.adaptivity > 1.) {
      throw std::invalid_argument("meshing.adaptivity must be a finite double in [0.0, 1.0]");
    }
    // Reuse the algorithm in this process, with this node's own parameters.
    algorithm_ = loader_.createSharedInstance("preentend_perception/MorphologicalShrinkWrap");
    algorithm_->configure(*this, "morphological");
    // The plugin caches its settings. Reject changes explicitly instead of
    // accepting parameter updates that would not change the actual algorithm.
    parameter_callback_ = add_on_set_parameters_callback(
      [](const std::vector<rclcpp::Parameter> &parameters) {
        rcl_interfaces::msg::SetParametersResult result;
        result.successful = true;
        for (const auto &parameter : parameters) {
          if (parameter.get_name().rfind("morphological.", 0) == 0) {
            result.successful = false;
            result.reason = "Morphological settings are startup-only; edit the pipeline config and restart";
            break;
          }
        }
        return result;
      });
    openvdb::initialize();
    server_ = create_service<srv::SurfaceReconstruction>("surface_reconstruction",
      [this](const std::shared_ptr<srv::SurfaceReconstruction::Request> request,
      std::shared_ptr<srv::SurfaceReconstruction::Response> response) {process(*request, *response);});
    RCLCPP_INFO(get_logger(), "Surface reconstruction pipeline ready: %s -> %s", jobs_folder_.c_str(), output_filename_.c_str());
  }

private:
  bool inside_jobs(const fs::path &path) const
  {
    const auto relative = fs::weakly_canonical(path).lexically_relative(jobs_folder_);
    return !relative.empty() && *relative.begin() != "..";
  }

  void process(const srv::SurfaceReconstruction::Request &request, srv::SurfaceReconstruction::Response &response)
  {
    response.status = false;
    response.mesh_id.clear();
    std::string stage = "Input validation";
    try {
      const std::regex identifier("[A-Za-z0-9_-][A-Za-z0-9_.-]*");
      if (!std::regex_match(request.job_id, identifier) || !std::regex_match(request.scan_id, identifier)) {
        throw std::invalid_argument("job_id and scan_id must be nonempty path components without separators");
      }
      const fs::path relative = fs::path(request.job_id) / request.scan_id;
      const auto directory = jobs_folder_ / relative;
      const auto input_file = directory / "fused.pcd";
      const auto output_file = directory / output_filename_;
      if (!inside_jobs(directory) || !inside_jobs(input_file) || fs::is_symlink(output_file)) {
        throw std::invalid_argument("Scan/cloud escapes jobs_folder or output is a symlink");
      }
      if (!fs::is_regular_file(input_file)) {
        throw std::invalid_argument("Input fused.pcd does not exist: " + relative.string());
      }
      if (fs::is_directory(output_file)) {
        throw std::invalid_argument("Output filename is a directory");
      }
      const auto input = cloud_input::read_input(input_file);
      WorkDirectory work(directory);
      const auto raw_mesh = work.path / "mesh.ply";
      const auto raw_sdf = work.path / "mesh_sdf.vdb";
      const auto smooth_sdf = work.path / "mesh_sdf_smooth.vdb";
      const auto final_file = work.path / "final.ply";
      stage = "Morphological shrink wrap";
      RCLCPP_INFO(get_logger(), "%s: %s (%zu points)", relative.c_str(), stage.c_str(), input.points.size());
      {
        auto reconstructed = algorithm_->reconstruct(input.points);
        mesh_extraction::Mesh mesh{std::move(reconstructed.vertices), std::move(reconstructed.triangles), input.frame};
        mesh_extraction::write_ply(raw_mesh, mesh, relative.generic_string() + "/fused", "source_cloud");
      }
      stage = "Signed distance conversion";
      RCLCPP_INFO(get_logger(), "%s: %s", relative.c_str(), stage.c_str());
      {
        const auto mesh = signed_distance::read_mesh(raw_mesh);
        signed_distance::write_sdf(mesh, sdf_, "internal/morphological_mesh", raw_sdf);
      }
      stage = "Curvature smoothing";
      RCLCPP_INFO(get_logger(), "%s: %s (%s)", relative.c_str(), stage.c_str(), smoothing_.algorithm.c_str());
      sdf_smoothing::smooth_file(raw_sdf, smooth_sdf, "internal/morphological_sdf", smoothing_);
      stage = "Final mesh extraction";
      RCLCPP_INFO(get_logger(), "%s: %s", relative.c_str(), stage.c_str());
      const auto mesh = mesh_extraction::extract_mesh(smooth_sdf, meshing_);
      mesh_extraction::write_ply(final_file, mesh, relative.generic_string() + "/fused", "source_cloud");
      stage = "Saving mesh";
      if (!rclcpp::ok()) {throw std::runtime_error("Pipeline interrupted by ROS shutdown");}
      fs::rename(final_file, output_file);
      response.status = true;
      auto mesh_id = relative / output_filename_;
      mesh_id.replace_extension();
      response.mesh_id = mesh_id.generic_string();
      response.message = "Processed " + std::to_string(input.points.size()) +
        " finite points: MorphologicalShrinkWrap -> SDF -> " + smoothing_.algorithm +
        " -> mesh (" + std::to_string(mesh.vertices.size()) + " vertices, " +
        std::to_string(mesh.triangles.size()) + " triangles)";
    } catch (const std::exception &error) {
      response.message = stage + ": " + error.what();
      RCLCPP_WARN(get_logger(), "Surface reconstruction pipeline failed: %s", response.message.c_str());
    }
  }

  fs::path jobs_folder_;
  std::string output_filename_;
  signed_distance::Settings sdf_;
  sdf_smoothing::Settings smoothing_;
  mesh_extraction::Settings meshing_;
  pluginlib::ClassLoader<SurfaceReconstruction> loader_;
  std::shared_ptr<SurfaceReconstruction> algorithm_;
  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr parameter_callback_;
  rclcpp::Service<srv::SurfaceReconstruction>::SharedPtr server_;
};
}  // namespace preentend_perception

int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);
  int result = 0;
  try {
    rclcpp::spin(std::make_shared<preentend_perception::SurfaceReconstructionService>());
  } catch (const std::exception &error) {
    RCLCPP_ERROR(rclcpp::get_logger("surface_reconstruction_service"), "%s", error.what());
    result = 1;
  }
  rclcpp::shutdown();
  return result;
}

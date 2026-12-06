#pragma once

#include <filesystem>
#include <string>

#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl/PolygonMesh.h>
#include <yaml-cpp/yaml.h>

namespace custom_perception
{

enum class DataKind { cloud, cloud_with_normals, mesh };

struct ProcessingData
{
  pcl::PointCloud<pcl::PointXYZ>::Ptr cloud{new pcl::PointCloud<pcl::PointXYZ>};
  pcl::PointCloud<pcl::PointNormal>::Ptr normals{new pcl::PointCloud<pcl::PointNormal>};
  pcl::PolygonMesh mesh;
  DataKind current_kind{DataKind::cloud};
  bool mesh_is_closed{false};
  bool mesh_validation_performed{false};
  std::filesystem::path output_directory;
};

// Plugins must declare their input and output types so the pipeline can be
// validated before acquisition starts. Each plugin saves its own stage output.
class ProcessingStage
{
public:
  virtual ~ProcessingStage() = default;
  virtual DataKind input_kind() const = 0;
  virtual DataKind output_kind() const = 0;
  virtual bool accepts_input(DataKind kind) const {return kind == input_kind();}
  virtual void validate(const YAML::Node & options) const {(void)options;}
  virtual bool validates_closed_mesh() const {return false;}
  // Existing closed-mesh validators also count as general mesh validators.
  virtual bool validates_mesh() const {return validates_closed_mesh();}
  virtual void run(ProcessingData & data, const YAML::Node & options,
    const std::string & artifact_name) = 0;
};

}  // namespace custom_perception

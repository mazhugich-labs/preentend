#include "custom_perception/processing_stage.hpp"
#include "custom_perception/plugin_options.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <fstream>
#include <map>
#include <set>
#include <stdexcept>
#include <string>
#include <utility>

#include <Eigen/Geometry>

#include <pcl/common/io.h>
#include <pcl/conversions.h>
#include <pcl/features/normal_3d.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl/io/pcd_io.h>
#include <pcl/io/ply_io.h>
#include <pcl/search/kdtree.h>
#include <pcl/surface/mls.h>
#include <pcl/surface/gp3.h>
#include <pcl/surface/poisson.h>
#include <pluginlib/class_list_macros.hpp>

namespace custom_perception
{
namespace
{
double positive_option(const YAML::Node & options, const char * name)
{
  if (!options || !options.IsMap() || !options[name]) {
    throw std::invalid_argument(std::string("Missing option: ") + name);
  }
  const double value = options[name].as<double>();
  if (!std::isfinite(value) || value <= 0.0) {
    throw std::invalid_argument(std::string("Option must be positive and finite: ") + name);
  }
  return value;
}

void save_cloud(const std::filesystem::path & path, const pcl::PointCloud<pcl::PointXYZ> & cloud)
{
  if (pcl::io::savePCDFileBinary(path.string(), cloud) != 0) {
    throw std::runtime_error("Failed to save cloud: " + path.string());
  }
}
}  // namespace

class VoxelStage : public ProcessingStage
{
public:
  DataKind input_kind() const override {return DataKind::cloud;}
  DataKind output_kind() const override {return DataKind::cloud;}
  void validate(const YAML::Node & options) const override
  {
    validate_option_names(options, {"leaf_size"});
    const float leaf = static_cast<float>(positive_option(options, "leaf_size"));
    if (!std::isfinite(leaf) || leaf <= 0.0f) {
      throw std::invalid_argument("leaf_size is outside the supported float range");
    }
  }
  void run(ProcessingData & data, const YAML::Node & options, const std::string & name) override
  {
    const float leaf = static_cast<float>(positive_option(options, "leaf_size"));
    if (!std::isfinite(leaf) || leaf <= 0.0f) {
      throw std::invalid_argument("leaf_size is outside the supported float range");
    }
    pcl::VoxelGrid<pcl::PointXYZ> filter;
    filter.setInputCloud(data.cloud);
    filter.setLeafSize(leaf, leaf, leaf);
    pcl::PointCloud<pcl::PointXYZ>::Ptr output(new pcl::PointCloud<pcl::PointXYZ>);
    filter.filter(*output);
    if (output->empty()) {throw std::runtime_error("Voxel stage produced an empty cloud");}
    save_cloud(data.output_directory / (name + ".pcd"), *output);
    data.cloud = output;
  }
};

class MovingLeastSquaresStage : public ProcessingStage
{
public:
  DataKind input_kind() const override {return DataKind::cloud;}
  DataKind output_kind() const override {return DataKind::cloud_with_normals;}
  void validate(const YAML::Node & options) const override
  {
    validate_option_names(options, {"search_radius", "viewpoint", "polynomial_order"});
    positive_option(options, "search_radius");
    if (options["polynomial_order"] && options["polynomial_order"].as<int>() < 1) {
      throw std::invalid_argument("polynomial_order must be a positive integer");
    }
    const auto viewpoint = options["viewpoint"];
    if (!viewpoint || !viewpoint.IsSequence() || viewpoint.size() != 3) {
      throw std::invalid_argument("viewpoint must contain three coordinates in the target frame");
    }
    for (const auto & coordinate : viewpoint) {
      if (!std::isfinite(coordinate.as<float>())) {
        throw std::invalid_argument("viewpoint coordinates must be finite");
      }
    }
  }
  void run(ProcessingData & data, const YAML::Node & options, const std::string & name) override
  {
    const double radius = positive_option(options, "search_radius");
    const auto viewpoint = options["viewpoint"];
    if (!viewpoint || !viewpoint.IsSequence() || viewpoint.size() != 3) {
      throw std::invalid_argument("viewpoint must contain three coordinates in the target frame");
    }
    const float x = viewpoint[0].as<float>();
    const float y = viewpoint[1].as<float>();
    const float z = viewpoint[2].as<float>();
    if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(z)) {
      throw std::invalid_argument("viewpoint coordinates must be finite");
    }
    pcl::MovingLeastSquares<pcl::PointXYZ, pcl::PointNormal> mls;
    mls.setInputCloud(data.cloud);
    mls.setSearchMethod(pcl::search::KdTree<pcl::PointXYZ>::Ptr(
        new pcl::search::KdTree<pcl::PointXYZ>));
    mls.setSearchRadius(radius);
    if (options["polynomial_order"]) {
      mls.setPolynomialOrder(options["polynomial_order"].as<int>());
    }
    mls.setComputeNormals(true);
    pcl::PointCloud<pcl::PointNormal>::Ptr output(new pcl::PointCloud<pcl::PointNormal>);
    mls.process(*output);
    if (output->empty()) {throw std::runtime_error("Smoothing produced an empty cloud");}
    for (auto & point : *output) {
      if (!std::isfinite(point.x) || !std::isfinite(point.y) || !std::isfinite(point.z) ||
        !std::isfinite(point.normal_x) || !std::isfinite(point.normal_y) ||
        !std::isfinite(point.normal_z))
      {
        throw std::runtime_error("Smoothing produced non-finite points or normals");
      }
      pcl::flipNormalTowardsViewpoint(
        point, x, y, z, point.normal_x, point.normal_y, point.normal_z);
    }
    const auto path = data.output_directory / (name + ".pcd");
    if (pcl::io::savePCDFileBinary(path.string(), *output) != 0) {
      throw std::runtime_error("Failed to save cloud with normals: " + path.string());
    }
    data.normals = output;
  }
};

class GP3Stage : public ProcessingStage
{
public:
  DataKind input_kind() const override {return DataKind::cloud_with_normals;}
  DataKind output_kind() const override {return DataKind::mesh;}
  void validate(const YAML::Node & options) const override
  {
    validate_option_names(options, {"search_radius", "mu", "max_nearest_neighbors",
      "max_surface_angle", "min_triangle_angle", "max_triangle_angle", "normal_consistency"});
    positive_option(options, "search_radius");
    if (options["mu"]) {positive_option(options, "mu");}
    if (options["max_nearest_neighbors"] && options["max_nearest_neighbors"].as<int>() < 3) {
      throw std::invalid_argument("max_nearest_neighbors must be at least 3");
    }
    const double pi = std::acos(-1.0);
    for (const char * name : {"max_surface_angle", "min_triangle_angle", "max_triangle_angle"}) {
      if (options[name]) {
        const double value = options[name].as<double>();
        if (!std::isfinite(value) || value <= 0.0 || value >= pi) {
          throw std::invalid_argument(std::string(name) + " must be between 0 and pi radians");
        }
      }
    }
    const double minimum = options["min_triangle_angle"] ?
      options["min_triangle_angle"].as<double>() : pi / 18.0;
    const double maximum = options["max_triangle_angle"] ?
      options["max_triangle_angle"].as<double>() : 2.0 * pi / 3.0;
    if (minimum >= maximum) {throw std::invalid_argument("Minimum triangle angle must be less than maximum");}
    if (options["normal_consistency"]) {(void)options["normal_consistency"].as<bool>();}
  }
  void run(ProcessingData & data, const YAML::Node & options, const std::string & name) override
  {
    validate(options);
    if (!data.normals || data.normals->empty()) {
      throw std::invalid_argument("GP3 requires a non-empty cloud with normals");
    }
    pcl::GreedyProjectionTriangulation<pcl::PointNormal> gp3;
    gp3.setInputCloud(data.normals);
    gp3.setSearchMethod(pcl::search::KdTree<pcl::PointNormal>::Ptr(
        new pcl::search::KdTree<pcl::PointNormal>));
    gp3.setSearchRadius(options["search_radius"].as<double>());
    gp3.setMu(options["mu"] ? options["mu"].as<double>() : 2.5);
    if (options["max_nearest_neighbors"]) {
      gp3.setMaximumNearestNeighbors(options["max_nearest_neighbors"].as<int>());
    }
    if (options["max_surface_angle"]) {gp3.setMaximumSurfaceAngle(options["max_surface_angle"].as<double>());}
    if (options["min_triangle_angle"]) {gp3.setMinimumAngle(options["min_triangle_angle"].as<double>());}
    if (options["max_triangle_angle"]) {gp3.setMaximumAngle(options["max_triangle_angle"].as<double>());}
    if (options["normal_consistency"]) {gp3.setNormalConsistency(options["normal_consistency"].as<bool>());}
    gp3.reconstruct(data.mesh);
    pcl::PointCloud<pcl::PointXYZ> vertices;
    pcl::fromPCLPointCloud2(data.mesh.cloud, vertices);
    std::vector<pcl::Vertices> faces;
    faces.reserve(data.mesh.polygons.size());
    size_t degenerate_faces = 0;
    size_t duplicate_faces = 0;
    size_t nonmanifold_faces = 0;
    std::set<std::array<pcl::index_t, 3>> seen_faces;
    std::map<std::pair<pcl::index_t, pcl::index_t>, size_t> edge_counts;
    for (const auto & triangle : data.mesh.polygons) {
      if (triangle.vertices.size() != 3) {throw std::runtime_error("GP3 produced a non-triangle face");}
      const auto a = triangle.vertices[0];
      const auto b = triangle.vertices[1];
      const auto c = triangle.vertices[2];
      if (a < 0 || b < 0 || c < 0 || static_cast<size_t>(a) >= vertices.size() ||
        static_cast<size_t>(b) >= vertices.size() || static_cast<size_t>(c) >= vertices.size())
      {
        throw std::runtime_error("GP3 produced an invalid triangle index");
      }
      const auto & pa = vertices[a];
      const auto & pb = vertices[b];
      const auto & pc = vertices[c];
      if (!std::isfinite(pa.x) || !std::isfinite(pa.y) || !std::isfinite(pa.z) ||
        !std::isfinite(pb.x) || !std::isfinite(pb.y) || !std::isfinite(pb.z) ||
        !std::isfinite(pc.x) || !std::isfinite(pc.y) || !std::isfinite(pc.z))
      {
        throw std::runtime_error("GP3 produced a triangle with non-finite vertices");
      }
      const auto area_squared = (pb.getVector3fMap() - pa.getVector3fMap()).cross(
        pc.getVector3fMap() - pa.getVector3fMap()).squaredNorm();
      if (a == b || b == c || c == a || area_squared == 0.0f) {
        ++degenerate_faces;
        continue;
      }
      std::array<pcl::index_t, 3> face_key{a, b, c};
      std::sort(face_key.begin(), face_key.end());
      if (seen_faces.count(face_key)) {++duplicate_faces; continue;}
      const std::pair<pcl::index_t, pcl::index_t> edges[] = {
        std::minmax(a, b), std::minmax(b, c), std::minmax(c, a)};
      if (std::any_of(std::begin(edges), std::end(edges), [&edge_counts](const auto & edge) {
          return edge_counts[edge] >= 2;
        }))
      {
        ++nonmanifold_faces;
        continue;
      }
      seen_faces.insert(face_key);
      for (const auto & edge : edges) {++edge_counts[edge];}
      faces.push_back(triangle);
    }
    data.mesh.polygons = std::move(faces);
    if (data.mesh.polygons.empty()) {throw std::runtime_error("GP3 produced no non-degenerate triangles");}
    const auto stats_path = data.output_directory / (name + "_gp3_stats.txt");
    std::ofstream stats(stats_path);
    if (!stats) {throw std::runtime_error("Failed to save GP3 statistics: " + stats_path.string());}
    stats << "Faces retained: " << data.mesh.polygons.size() << '\n' <<
      "Degenerate faces discarded: " << degenerate_faces << '\n' <<
      "Duplicate faces discarded: " << duplicate_faces << '\n' <<
      "Faces discarded to avoid non-manifold edges: " << nonmanifold_faces << '\n';
    if (!stats) {throw std::runtime_error("Failed to write GP3 statistics: " + stats_path.string());}
    const auto path = data.output_directory / (name + ".ply");
    if (pcl::io::savePLYFile(path.string(), data.mesh) != 0) {
      throw std::runtime_error("Failed to save GP3 mesh: " + path.string());
    }
  }
};

class PoissonStage : public ProcessingStage
{
public:
  DataKind input_kind() const override {return DataKind::cloud_with_normals;}
  DataKind output_kind() const override {return DataKind::mesh;}
  void validate(const YAML::Node & options) const override
  {
    validate_option_names(options,
      {"depth", "samples_per_node", "point_weight", "scale", "min_depth", "solver_divide", "iso_divide"});
    if (!options || !options.IsMap() || !options["depth"]) {
      throw std::invalid_argument("Missing option: depth");
    }
    const int depth = options["depth"].as<int>();
    if (depth < 2 || depth > 30) {
      throw std::invalid_argument("Poisson depth must be between 2 and 30");
    }
    for (const char * name : {"samples_per_node", "scale"}) {
      if (options[name]) {
        const float value = options[name].as<float>();
        if (!std::isfinite(value) || value <= 0.0f) {
          throw std::invalid_argument(std::string(name) + " must be positive and finite");
        }
      }
    }
    if (options["point_weight"]) {
      const float weight = options["point_weight"].as<float>();
      if (!std::isfinite(weight) || weight < 0.0f) {
        throw std::invalid_argument("point_weight must be non-negative and finite");
      }
    }
    for (const char * name : {"min_depth", "solver_divide", "iso_divide"}) {
      if (options[name] && options[name].as<int>() < 1) {
        throw std::invalid_argument(std::string(name) + " must be a positive integer");
      }
    }
    if (options["min_depth"] && options["min_depth"].as<int>() > depth) {
      throw std::invalid_argument("min_depth cannot exceed depth");
    }
  }
  void run(ProcessingData & data, const YAML::Node & options, const std::string & name) override
  {
    if (!options["depth"]) {throw std::invalid_argument("Missing option: depth");}
    const int depth = options["depth"].as<int>();
    if (depth <= 0) {throw std::invalid_argument("Poisson depth must be positive");}
    pcl::Poisson<pcl::PointNormal> reconstruction;
    reconstruction.setDepth(depth);
    if (options["samples_per_node"]) {reconstruction.setSamplesPerNode(options["samples_per_node"].as<float>());}
    if (options["point_weight"]) {reconstruction.setPointWeight(options["point_weight"].as<float>());}
    if (options["scale"]) {reconstruction.setScale(options["scale"].as<float>());}
    if (options["min_depth"]) {reconstruction.setMinDepth(options["min_depth"].as<int>());}
    if (options["solver_divide"]) {reconstruction.setSolverDivide(options["solver_divide"].as<int>());}
    if (options["iso_divide"]) {reconstruction.setIsoDivide(options["iso_divide"].as<int>());}
    reconstruction.setInputCloud(data.normals);
    reconstruction.reconstruct(data.mesh);
    if (data.mesh.polygons.empty()) {throw std::runtime_error("Reconstruction produced an empty mesh");}
    const auto path = data.output_directory / (name + ".ply");
    if (pcl::io::savePLYFile(path.string(), data.mesh) != 0) {
      throw std::runtime_error("Failed to save mesh: " + path.string());
    }
  }
};

class MeshValidationStage : public ProcessingStage
{
public:
  DataKind input_kind() const override {return DataKind::mesh;}
  DataKind output_kind() const override {return DataKind::mesh;}
  bool validates_mesh() const override {return true;}
  void validate(const YAML::Node & options) const override {validate_option_names(options, {});}
  void run(ProcessingData & data, const YAML::Node &, const std::string & name) override
  {
    pcl::PointCloud<pcl::PointXYZ> vertices;
    pcl::fromPCLPointCloud2(data.mesh.cloud, vertices);
    if (vertices.empty() || data.mesh.polygons.empty()) {
      throw std::runtime_error("Mesh has no vertices or faces");
    }
    std::map<std::pair<uint32_t, uint32_t>, size_t> counts;
    for (const auto & polygon : data.mesh.polygons) {
      if (polygon.vertices.size() != 3) {throw std::runtime_error("Mesh contains a non-triangle face");}
      for (size_t i = 0; i < 3; ++i) {
        const auto a = polygon.vertices[i];
        const auto b = polygon.vertices[(i + 1) % 3];
        if (a < 0 || b < 0 || static_cast<size_t>(a) >= vertices.size() ||
          static_cast<size_t>(b) >= vertices.size() || a == b)
        {
          throw std::runtime_error("Mesh contains an invalid triangle index or degenerate edge");
        }
        const auto & point = vertices[a];
        if (!std::isfinite(point.x) || !std::isfinite(point.y) || !std::isfinite(point.z)) {
          throw std::runtime_error("Mesh contains a non-finite vertex in a face");
        }
        ++counts[std::minmax(a, b)];
      }
      const auto & a = vertices[polygon.vertices[0]];
      const auto & b = vertices[polygon.vertices[1]];
      const auto & c = vertices[polygon.vertices[2]];
      if ((b.getVector3fMap() - a.getVector3fMap()).cross(
          c.getVector3fMap() - a.getVector3fMap()).squaredNorm() == 0.0f)
      {
        throw std::runtime_error("Mesh contains a zero-area triangle");
      }
    }
    size_t boundary_edges = 0;
    size_t nonmanifold_edges = 0;
    for (const auto & edge : counts) {
      if (edge.second == 1) {++boundary_edges;}
      if (edge.second > 2) {++nonmanifold_edges;}
    }
    data.mesh_validation_performed = true;
    data.mesh_is_closed = boundary_edges == 0 && nonmanifold_edges == 0;
    const auto path = data.output_directory / (name + ".txt");
    std::ofstream out(path);
    if (!out) {throw std::runtime_error("Failed to save mesh validation: " + path.string());}
    out << "Faces: " << data.mesh.polygons.size() << '\n' <<
      "Boundary edges: " << boundary_edges << '\n' <<
      "Non-manifold edges: " << nonmanifold_edges << '\n' <<
      "Closed by edge count: " << (data.mesh_is_closed ? "true" : "false") << '\n';
    if (!out) {throw std::runtime_error("Failed to write mesh validation: " + path.string());}
    if (nonmanifold_edges) {throw std::runtime_error("Mesh contains non-manifold edges");}
  }
};

class ClosedMeshValidationStage : public ProcessingStage
{
public:
  DataKind input_kind() const override {return DataKind::mesh;}
  DataKind output_kind() const override {return DataKind::mesh;}
  bool validates_closed_mesh() const override {return true;}
  void validate(const YAML::Node & options) const override {validate_option_names(options, {});}
  void run(ProcessingData & data, const YAML::Node &, const std::string & name) override
  {
    std::map<std::pair<uint32_t, uint32_t>, unsigned int> counts;
    for (const auto & polygon : data.mesh.polygons) {
      if (polygon.vertices.size() < 3) {throw std::runtime_error("Mesh has a degenerate polygon");}
      for (size_t i = 0; i < polygon.vertices.size(); ++i) {
        const auto a = polygon.vertices[i];
        const auto b = polygon.vertices[(i + 1) % polygon.vertices.size()];
        if (a == b) {throw std::runtime_error("Mesh has a degenerate edge");}
        ++counts[std::minmax(a, b)];
      }
    }
    data.mesh_validation_performed = true;
    data.mesh_is_closed = !counts.empty();
    for (const auto & edge : counts) {
      if (edge.second != 2) {data.mesh_is_closed = false; break;}
    }
    const auto path = data.output_directory / (name + ".txt");
    std::ofstream out(path);
    if (!out) {throw std::runtime_error("Failed to save mesh validation: " + path.string());}
    out << "Every edge belongs to exactly two polygons: " <<
      (data.mesh_is_closed ? "true" : "false") << '\n';
    if (!out) {throw std::runtime_error("Failed to write mesh validation: " + path.string());}
    if (!data.mesh_is_closed) {throw std::runtime_error("Mesh failed closed-edge validation");}
  }
};
}  // namespace custom_perception

PLUGINLIB_EXPORT_CLASS(custom_perception::VoxelStage, custom_perception::ProcessingStage)
PLUGINLIB_EXPORT_CLASS(custom_perception::MovingLeastSquaresStage, custom_perception::ProcessingStage)
PLUGINLIB_EXPORT_CLASS(custom_perception::GP3Stage, custom_perception::ProcessingStage)
PLUGINLIB_EXPORT_CLASS(custom_perception::MeshValidationStage, custom_perception::ProcessingStage)
PLUGINLIB_EXPORT_CLASS(custom_perception::PoissonStage, custom_perception::ProcessingStage)
PLUGINLIB_EXPORT_CLASS(custom_perception::ClosedMeshValidationStage, custom_perception::ProcessingStage)

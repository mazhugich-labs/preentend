#ifndef PREENTEND_COOPERATIVE_EVOLUTIONS_GEOMETRY_HPP_
#define PREENTEND_COOPERATIVE_EVOLUTIONS_GEOMETRY_HPP_

#include <memory>
#include <vector>
#include <Eigen/Core>
#include <Eigen/Geometry>
#include <CGAL/Exact_predicates_inexact_constructions_kernel.h>
#include <CGAL/Surface_mesh.h>
#include "preentend_perception/surface_reconstruction.hpp"

namespace preentend_perception::cooperative
{
using Kernel = CGAL::Exact_predicates_inexact_constructions_kernel;
using Mesh = CGAL::Surface_mesh<Kernel::Point_3>;
using Vec = Eigen::Vector3d;
using Positions = std::vector<Vec>;

inline Vec vector(const Kernel::Point_3 &p) {return {p.x(), p.y(), p.z()};}
inline Kernel::Point_3 point(const Vec &v) {return {v.x(), v.y(), v.z()};}

// K-nearest, inverse-square weighted unsigned point field (paper, Eq. 2).
class PointField
{
public:
  PointField(const Positions &points, int normal_neighbors, int field_neighbors, double normal_weight);
  ~PointField();
  double distance(const Vec &query) const;
  double nearest_distance(const Vec &query) const;
  Vec segment_target(const Vec &outer, const Vec &inner, int neighbors) const;
  double spacing() const;
private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

// Exact closest-triangle queries; the mesh must remain unchanged during use.
class FrontQuery
{
public:
  explicit FrontQuery(const Mesh &mesh);
  ~FrontQuery();
  Vec closest(const Vec &query) const;
  double distance(const Vec &query) const;
  bool inside(const Vec &query) const;
  bool crosses(const Vec &a, const Vec &b) const;
private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

Mesh sphere(const Vec &center, double radius);
Positions positions(const Mesh &mesh);
Positions normals(const Mesh &mesh);
void set_positions(Mesh &mesh, const Positions &points);
// Stacked least squares: wf*(x-target), wp*(x-old), ws*L*x.
Positions fit(const Mesh &mesh, const Positions &targets, double force_weight,
              double preserve_weight, double smoothness_weight);
void remesh(Mesh &mesh, double edge_length, int iterations, size_t max_vertices);
bool repair(Mesh &mesh);
bool valid(const Mesh &mesh);
bool nested(const Mesh &moving, const Mesh &opposite, bool inner);
TriangleMesh output(const Mesh &mesh, const Vec &center, double scale);
}  // namespace preentend_perception::cooperative
#endif

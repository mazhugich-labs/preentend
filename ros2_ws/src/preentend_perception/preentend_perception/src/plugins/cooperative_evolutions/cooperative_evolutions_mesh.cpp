#include "cooperative_evolutions_geometry.hpp"

#include <cmath>
#include <limits>
#include <map>
#include <stdexcept>
#include <Eigen/SparseCholesky>
#include <CGAL/boost/graph/iterator.h>

namespace preentend_perception::cooperative
{
Mesh sphere(const Vec &center, double radius)
{
  Positions points{{1., 0., 0.}, {-1., 0., 0.}, {0., 1., 0.},
                   {0., -1., 0.}, {0., 0., 1.}, {0., 0., -1.}};
  std::vector<std::array<size_t, 3>> triangles{{0, 2, 4}, {2, 1, 4}, {1, 3, 4}, {3, 0, 4},
                                            {2, 0, 5}, {1, 2, 5}, {3, 1, 5}, {0, 3, 5}};
  for (int level = 0; level < 2; ++level) {
    std::map<std::pair<size_t, size_t>, size_t> midpoints;
    auto midpoint = [&](size_t a, size_t b) {
      auto key = std::minmax(a, b);
      auto [it, inserted] = midpoints.emplace(key, points.size());
      if (inserted) {
        points.push_back((points[a] + points[b]).normalized());
      }
      return it->second;
    };
    std::vector<std::array<size_t, 3>> refined;
    for (const auto &t : triangles) {
      const auto a = midpoint(t[0], t[1]), b = midpoint(t[1], t[2]), c = midpoint(t[2], t[0]);
      refined.insert(refined.end(), {{t[0], a, c}, {a, t[1], b}, {c, b, t[2]}, {a, b, c}});
    }
    triangles = std::move(refined);
  }
  Mesh result;
  for (const auto &p : points) {
    result.add_vertex(point(center + radius * p));
  }
  for (const auto &t : triangles) {
    result.add_face(Mesh::Vertex_index(t[0]), Mesh::Vertex_index(t[1]), Mesh::Vertex_index(t[2]));
  }
  return result;
}

Positions positions(const Mesh &mesh)
{
  Positions result;
  for (const auto v : mesh.vertices()) {
    result.push_back(vector(mesh.point(v)));
  }
  return result;
}
void set_positions(Mesh &mesh, const Positions &points)
{
  size_t i = 0;
  for (const auto v : mesh.vertices()) {
    if (!points.at(i).allFinite()) {
      throw std::runtime_error("Nonfinite cooperative evolution vertex");
    }
    mesh.point(v) = point(points[i++]);
  }
}

Positions normals(const Mesh &mesh)
{
  Positions result(mesh.number_of_vertices(), Vec::Zero());
  for (const auto f : mesh.faces()) {
    const auto h = mesh.halfedge(f);
    const auto a = mesh.source(h), b = mesh.target(h), c = mesh.target(mesh.next(h));
    const Vec n = (vector(mesh.point(b)) - vector(mesh.point(a))).cross(
      vector(mesh.point(c)) - vector(mesh.point(a)));
    result[a.idx()] += n;
    result[b.idx()] += n;
    result[c.idx()] += n;
  }
  for (auto &normal : result) {
    if (normal.norm() < 1e-14) {
      throw std::runtime_error("Degenerate front vertex normal");
    }
    normal.normalize();
  }
  return result;
}

Positions fit(const Mesh &mesh, const Positions &targets, double force_weight,
              double preserve_weight, double smoothness_weight)
{
  const auto old = positions(mesh);
  const int count = static_cast<int>(old.size());
  std::vector<std::map<int, double>> weights(count);
  for (const auto f : mesh.faces()) {
    std::array<int, 3> ids{};
    size_t i = 0;
    for (const auto v : CGAL::vertices_around_face(mesh.halfedge(f), mesh)) {
      ids.at(i++) = v.idx();
    }
    for (int k = 0; k < 3; ++k) {
      const int a = ids[k], b = ids[(k + 1) % 3], opposite = ids[(k + 2) % 3];
      const Vec u = old[a] - old[opposite], v = old[b] - old[opposite];
      const double area2 = u.cross(v).norm();
      if (area2 < 1e-16) {
        throw std::runtime_error("Degenerate triangle in cooperative evolution front");
      }
      const double cotangent = u.dot(v) / area2;
      weights[a][b] += cotangent;
      weights[b][a] += cotangent;
    }
  }
  std::vector<Eigen::Triplet<double>> triplets;
  for (int i = 0; i < count; ++i) {
    double norm = 0., sum = 0.;
    for (const auto &[j, weight] : weights[i]) {
      (void)j;
      norm += std::abs(weight);
    }
    if (norm < 1e-14) {
      throw std::runtime_error("Singular cotangent neighborhood");
    }
    for (const auto &[j, weight] : weights[i]) {
      triplets.emplace_back(i, j, weight / norm);
      sum += weight / norm;
    }
    triplets.emplace_back(i, i, -sum);
  }
  Eigen::SparseMatrix<double> laplacian(count, count), identity(count, count);
  laplacian.setFromTriplets(triplets.begin(), triplets.end());
  identity.setIdentity();
  const double wf = force_weight * force_weight, wp = preserve_weight * preserve_weight;
  Eigen::SparseMatrix<double> matrix = (wf + wp) * identity +
    smoothness_weight * smoothness_weight * (laplacian.transpose() * laplacian);
  Eigen::MatrixXd rhs(count, 3);
  for (int i = 0; i < count; ++i) {
    rhs.row(i) = (wf * targets.at(i) + wp * old[i]).transpose();
  }
  Eigen::SimplicialLDLT<Eigen::SparseMatrix<double>> solver;
  solver.compute(matrix);
  if (solver.info() != Eigen::Success) {
    throw std::runtime_error("Cooperative evolution least-squares factorization failed");
  }
  const Eigen::MatrixXd solution = solver.solve(rhs);
  if (solver.info() != Eigen::Success || !solution.allFinite()) {
    throw std::runtime_error("Cooperative evolution least-squares solve failed");
  }
  Positions result;
  for (int i = 0; i < count; ++i) {
    result.emplace_back(solution.row(i).transpose());
  }
  return result;
}

TriangleMesh output(const Mesh &mesh, const Vec &center, double scale)
{
  TriangleMesh result;
  if (mesh.number_of_vertices() > std::numeric_limits<uint32_t>::max()) {
    throw std::runtime_error("Cooperative evolution mesh exceeds the output index limit");
  }
  for (const auto &v : positions(mesh)) {
    const Vec p = v * scale + center;
    result.vertices.push_back({p.x(), p.y(), p.z()});
  }
  for (const auto f : mesh.faces()) {
    std::array<uint32_t, 3> triangle;
    size_t i = 0;
    for (const auto v : CGAL::vertices_around_face(mesh.halfedge(f), mesh)) {
      triangle.at(i++) = v.idx();
    }
    result.triangles.push_back(triangle);
  }
  return result;
}
}  // namespace preentend_perception::cooperative

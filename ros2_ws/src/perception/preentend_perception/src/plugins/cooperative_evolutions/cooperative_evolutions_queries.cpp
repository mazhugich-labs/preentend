#include "cooperative_evolutions_geometry.hpp"

#include <CGAL/AABB_face_graph_triangle_primitive.h>
#include <CGAL/AABB_traits.h>
#include <CGAL/AABB_tree.h>
#include <CGAL/Side_of_triangle_mesh.h>
#include <CGAL/Polygon_mesh_processing/intersection.h>

namespace preentend_perception::cooperative
{
struct FrontQuery::Impl
{
  using Primitive = CGAL::AABB_face_graph_triangle_primitive<Mesh>;
  using Tree = CGAL::AABB_tree<CGAL::AABB_traits<Kernel, Primitive>>;
  Tree tree;
  CGAL::Side_of_triangle_mesh<Mesh, Kernel> side;
  explicit Impl(const Mesh &mesh) : tree(faces(mesh).first, faces(mesh).second, mesh), side(tree)
  {
    tree.accelerate_distance_queries();
  }
};
FrontQuery::FrontQuery(const Mesh &mesh) : impl_(std::make_unique<Impl>(mesh)) {}
FrontQuery::~FrontQuery() = default;
Vec FrontQuery::closest(const Vec &query) const {return vector(impl_->tree.closest_point(point(query)));}
double FrontQuery::distance(const Vec &query) const {return (query - closest(query)).norm();}
bool FrontQuery::inside(const Vec &query) const {return impl_->side(point(query)) == CGAL::ON_BOUNDED_SIDE;}
bool FrontQuery::crosses(const Vec &a, const Vec &b) const
{
  return (a - b).squaredNorm() > 1e-24 && impl_->tree.do_intersect(Kernel::Segment_3(point(a), point(b)));
}

bool nested(const Mesh &moving, const Mesh &opposite, bool inner)
{
  if (CGAL::Polygon_mesh_processing::do_intersect(moving, opposite)) {
    return false;
  }
  if (inner) {
    FrontQuery outer(opposite);
    for (const auto v : moving.vertices()) {
      if (!outer.inside(vector(moving.point(v)))) {
        return false;
      }
    }
  } else {
    FrontQuery outer(moving);
    for (const auto v : opposite.vertices()) {
      if (!outer.inside(vector(opposite.point(v)))) {
        return false;
      }
    }
  }
  return true;
}
}  // namespace preentend_perception::cooperative

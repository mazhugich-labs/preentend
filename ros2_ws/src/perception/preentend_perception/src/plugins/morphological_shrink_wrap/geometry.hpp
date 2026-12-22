#pragma once

#include "morphological_shrink_wrap.hpp"
#include <CGAL/Exact_predicates_inexact_constructions_kernel.h>
#include <CGAL/Surface_mesh.h>

namespace preentend_perception::morphological_shrink_wrap
{
using Kernel = CGAL::Exact_predicates_inexact_constructions_kernel;
using Mesh = CGAL::Surface_mesh<Kernel::Point_3>;
Mesh to_mesh(const TriangleMesh &surface);
TriangleMesh from_mesh(const Mesh &mesh);
bool validate_mesh(Mesh &mesh, bool require_genus_zero);
void remesh(Mesh &mesh, double edge_length, int iterations, uint64_t max_vertices);
}  // namespace preentend_perception::morphological_shrink_wrap

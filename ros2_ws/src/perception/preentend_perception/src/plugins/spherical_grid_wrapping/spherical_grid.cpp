#include "spherical_grid_wrapping.hpp"

#include <cmath>
#include <stdexcept>

namespace preentend_perception::spherical_grid_wrapping
{
Grid make_grid(double angular_resolution_deg, uint64_t max_vertices)
{
  constexpr double pi = 3.14159265358979323846;
  const long double rows = std::ceil(180. / angular_resolution_deg);
  const long double columns = std::ceil(360. / angular_resolution_deg);
  if ((rows - 1.) * columns + 2. > max_vertices) {
    throw std::invalid_argument("Spherical grid exceeds algorithm.max_vertices");
  }
  const auto latitudes = static_cast<uint32_t>(rows);
  const auto longitudes = static_cast<uint32_t>(columns);
  Grid grid;
  grid.directions.push_back({0., 0., 1.});
  for (uint32_t i = 1; i < latitudes; ++i) {
    const double theta = pi * i / latitudes;
    for (uint32_t j = 0; j < longitudes; ++j) {
      const double phi = 2. * pi * j / longitudes;
      grid.directions.push_back({std::sin(theta) * std::cos(phi),
        std::sin(theta) * std::sin(phi), std::cos(theta)});
    }
  }
  const auto south = static_cast<uint32_t>(grid.directions.size());
  grid.directions.push_back({0., 0., -1.});
  grid.neighbors.resize(grid.directions.size());
  auto vertex = [longitudes](uint32_t i, uint32_t j) {return 1 + (i - 1) * longitudes + j % longitudes;};
  for (uint32_t j = 0; j < longitudes; ++j) {
    const auto first = vertex(1, j), last = vertex(latitudes - 1, j);
    grid.neighbors[0].push_back(first);
    grid.neighbors[south].push_back(last);
    grid.triangles.push_back({0, first, vertex(1, j + 1)});
    grid.triangles.push_back({last, south, vertex(latitudes - 1, j + 1)});
  }
  for (uint32_t i = 1; i < latitudes; ++i) {
    for (uint32_t j = 0; j < longitudes; ++j) {
      const auto a = vertex(i, j), b = vertex(i, j + 1);
      grid.neighbors[a] = {vertex(i, (j + longitudes - 1) % longitudes), b,
        i == 1 ? 0 : vertex(i - 1, j), i + 1 == latitudes ? south : vertex(i + 1, j)};
      if (i + 1 < latitudes) {
        const auto c = vertex(i + 1, j), d = vertex(i + 1, j + 1);
        grid.triangles.push_back({a, c, b});
        grid.triangles.push_back({b, c, d});
      }
    }
  }
  return grid;
}
}  // namespace preentend_perception::spherical_grid_wrapping

#include "mesh_extraction.hpp"

#include <algorithm>
#include <cstring>
#include <fstream>
#include <stdexcept>

namespace preentend_perception::mesh_extraction
{
namespace
{
template<typename T> void write_little(std::ostream &output, T value)
{
  std::array<char, sizeof(T)> bytes;
  std::memcpy(bytes.data(), &value, sizeof(value));
  const uint16_t endian_test = 1;
  if (*reinterpret_cast<const uint8_t *>(&endian_test) == 0) {
    std::reverse(bytes.begin(), bytes.end());
  }
  output.write(bytes.data(), bytes.size());
}
}  // namespace

void write_ply(const std::filesystem::path &path, const Mesh &mesh, const std::string &source_id,
  const std::string &source_kind)
{
  std::ofstream output(path, std::ios::binary | std::ios::trunc);
  output << "ply\nformat binary_little_endian 1.0\n";
  if (!mesh.frame.empty()) {
    output << "comment frame_id: " << mesh.frame << '\n';
  }
  if (!source_id.empty()) {
    output << "comment " << source_kind << ": " << source_id << '\n';
  }
  output << "element vertex " << mesh.vertices.size() << "\n"
    "property double x\nproperty double y\nproperty double z\n"
    "element face " << mesh.triangles.size() << "\n"
    "property list uchar uint vertex_indices\nend_header\n";
  for (const auto &point : mesh.vertices) {
    for (const auto value : point) {
      write_little(output, value);
    }
  }
  for (const auto &triangle : mesh.triangles) {
    output.put(static_cast<char>(3));
    for (const auto index : triangle) {
      write_little(output, index);
    }
  }
  output.close();
  if (!output) {
    throw std::runtime_error("Cannot finish writing PLY mesh");
  }
}
}  // namespace preentend_perception::mesh_extraction

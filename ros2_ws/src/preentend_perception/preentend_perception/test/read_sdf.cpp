// Test-only reader: inspect the on-disk artifact independently of the service.
#include <iomanip>
#include <iostream>
#include <stdexcept>
#include <string>
#include <openvdb/openvdb.h>
#include <openvdb/io/File.h>
#include <openvdb/tools/Interpolation.h>

int main(int argc, char **argv)
{
  try {
    if (argc < 2 || (argc - 2) % 3 != 0) {
      throw std::invalid_argument("Usage: read_sdf file.vdb [world_x world_y world_z ...]");
    }
    openvdb::initialize();
    openvdb::io::File file(argv[1]);
    file.open();
    const auto grids = file.getGrids();
    if (grids->size() != 1) {
      throw std::runtime_error("Expected exactly one grid");
    }
    const auto grid = openvdb::gridPtrCast<openvdb::FloatGrid>(grids->front());
    if (!grid) {
      throw std::runtime_error("Expected a FloatGrid");
    }
    const auto voxel = grid->voxelSize();
    const auto origin = grid->transform().indexToWorld(openvdb::Vec3d(0.));
    const auto frame = grid->getMetadata<openvdb::StringMetadata>("frame_id");
    std::cout << std::setprecision(17) << "{\"name\":" << std::quoted(grid->getName())
      << ",\"level_set\":" << (grid->getGridClass() == openvdb::GRID_LEVEL_SET ? "true" : "false")
      << ",\"voxel_size\":[" << voxel.x() << ',' << voxel.y() << ',' << voxel.z() << ']'
      << ",\"origin\":[" << origin.x() << ',' << origin.y() << ',' << origin.z() << ']'
      << ",\"background\":" << grid->background() << ",\"active_voxels\":" << grid->activeVoxelCount()
      << ",\"frame_id\":" << std::quoted(frame ? frame->value() : "")
      << ",\"source_mesh\":" << std::quoted(grid->metaValue<std::string>("source_mesh"))
      << ",\"distance_units\":" << std::quoted(grid->metaValue<std::string>("distance_units"))
      << ",\"sign_convention\":" << std::quoted(grid->metaValue<std::string>("sign_convention"))
      << ",\"exterior_band_width\":" << grid->metaValue<double>("exterior_band_width")
      << ",\"interior_band_width\":" << grid->metaValue<double>("interior_band_width")
      << ",\"samples\":[";
    const auto accessor = grid->getConstAccessor();
    const openvdb::tools::GridSampler<openvdb::FloatGrid::ConstAccessor, openvdb::tools::BoxSampler>
      sampler(accessor, grid->transform());
    for (int i = 2; i < argc; i += 3) {
      if (i > 2) {
        std::cout << ',';
      }
      std::cout << sampler.wsSample(openvdb::Vec3d(std::stod(argv[i]), std::stod(argv[i + 1]),
        std::stod(argv[i + 2])));
    }
    std::cout << "]}\n";
    file.close();
  } catch (const std::exception &error) {
    std::cerr << error.what() << '\n';
    return 1;
  }
  return 0;
}

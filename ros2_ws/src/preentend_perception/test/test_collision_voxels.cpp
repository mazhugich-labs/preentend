#include <limits>
#include <memory>
#include <gtest/gtest.h>
#include <moveit/planning_scene/planning_scene.hpp>
#include <srdfdom/model.h>
#include <urdf_parser/urdf_parser.h>
#include "collision_voxels.hpp"

using Request = preentend_perception::srv::CollisionVoxels::Request;
using Response = preentend_perception::srv::CollisionVoxels::Response;

Request request()
{
  Request req;
  req.resolution = 0.1;
  req.max_voxels = 100;
  req.cloud.header.frame_id = "world";
  sensor_msgs::PointCloud2Modifier modifier(req.cloud);
  modifier.setPointCloud2Fields(3, "x", 1, sensor_msgs::msg::PointField::FLOAT32,
    "y", 1, sensor_msgs::msg::PointField::FLOAT32, "z", 1, sensor_msgs::msg::PointField::FLOAT32);
  modifier.resize(4);
  sensor_msgs::PointCloud2Iterator<float> x(req.cloud, "x"), y(req.cloud, "y"), z(req.cloud, "z");
  for (float value : {0.15f, 0.16f, 2.15f, std::numeric_limits<float>::quiet_NaN()}) {
    *x = value; *y = 0.15f; *z = 0.15f;
    ++x; ++y; ++z;
  }
  return req;
}

TEST(CollisionVoxels, OccupiedSurfaceCellsRoundTripWithoutFillingEmptySpace)
{
  Response response;
  preentend_perception::collision_voxels(request(), response);
  ASSERT_TRUE(response.success);
  EXPECT_EQ(response.occupied_voxels, 2u);
  EXPECT_EQ(response.voxel_centers.width * response.voxel_centers.height, 2u);
  EXPECT_TRUE(response.octomap.binary);
  EXPECT_EQ(response.octomap.header.frame_id, "world");
  std::unique_ptr<octomap::AbstractOcTree> decoded(octomap_msgs::msgToMap(response.octomap));
  auto tree = dynamic_cast<octomap::OcTree *>(decoded.get());
  ASSERT_NE(tree, nullptr);
  ASSERT_NE(tree->search(0.15, 0.15, 0.15), nullptr);
  EXPECT_TRUE(tree->isNodeOccupied(tree->search(0.15, 0.15, 0.15)));
  ASSERT_NE(tree->search(2.15, 0.15, 0.15), nullptr);
  EXPECT_TRUE(tree->isNodeOccupied(tree->search(2.15, 0.15, 0.15)));
  EXPECT_EQ(tree->search(1.15, 0.15, 0.15), nullptr);
}

TEST(CollisionVoxels, RejectsInvalidLayoutEmptyCloudLimitsAndCoordinateOverflow)
{
  Response response;
  auto req = request();
  req.max_voxels = 1;
  EXPECT_THROW(preentend_perception::collision_voxels(req, response), std::invalid_argument);
  req = request();
  req.cloud.data.pop_back();
  EXPECT_THROW(preentend_perception::collision_voxels(req, response), std::invalid_argument);
  req = request();
  req.resolution = 0;
  EXPECT_THROW(preentend_perception::collision_voxels(req, response), std::invalid_argument);
  req = request();
  req.resolution = 1e-6;  // Points no longer fit in OctoMap's finite key range.
  EXPECT_THROW(preentend_perception::collision_voxels(req, response), std::invalid_argument);
  req = request();
  sensor_msgs::PointCloud2Iterator<float> x(req.cloud, "x");
  for (size_t i = 0; i < 4; ++i, ++x) {*x = std::numeric_limits<float>::quiet_NaN();}
  EXPECT_THROW(preentend_perception::collision_voxels(req, response), std::invalid_argument);
}

TEST(CollisionVoxels, HandlesBigEndianOrganizedPaddedCloud)
{
  auto req = request();
  req.cloud.width = 2;
  req.cloud.height = 2;
  req.cloud.row_step = 28;
  const auto original = req.cloud.data;
  req.cloud.data.assign(56, 0);
  for (size_t point = 0; point < 4; ++point) {
    for (size_t field = 0; field < 3; ++field) {
      for (size_t byte = 0; byte < 4; ++byte) {
        req.cloud.data[(point / 2) * 28 + (point % 2) * 12 + field * 4 + byte] =
          original[point * 12 + field * 4 + 3 - byte];
      }
    }
  }
  req.cloud.is_bigendian = true;
  Response response;
  preentend_perception::collision_voxels(req, response);
  EXPECT_TRUE(response.success);
  EXPECT_EQ(response.occupied_voxels, 2u);
}

TEST(CollisionVoxels, MoveItReplacesBBoxChecksOccupiedCellsAndClearsMapOnNextScan)
{
  auto urdf = urdf::parseURDF(R"(
    <robot name="voxel_test"><link name="world"/><link name="probe">
      <collision><geometry><sphere radius="0.02"/></geometry></collision></link>
      <joint name="probe_x" type="prismatic"><parent link="world"/><child link="probe"/>
        <origin xyz="0.15 0.15 0.15"/><axis xyz="1 0 0"/>
        <limit lower="0" upper="5" effort="1" velocity="1"/></joint></robot>)");
  ASSERT_NE(urdf, nullptr);
  auto srdf = std::make_shared<srdf::Model>();
  ASSERT_TRUE(srdf->initString(*urdf, "<robot name='voxel_test'/>"));
  auto model = std::make_shared<moveit::core::RobotModel>(urdf, srdf);
  planning_scene::PlanningScene scene(model);
  moveit_msgs::msg::PlanningScene initial;
  initial.is_diff = true;
  initial.robot_state.is_diff = true;
  moveit_msgs::msg::CollisionObject box;
  box.header.frame_id = "world";
  box.id = "scan_bbox";
  box.pose.orientation.w = 1;
  shape_msgs::msg::SolidPrimitive primitive;
  primitive.type = primitive.BOX;
  primitive.dimensions = {5., 5., 5.};
  box.primitives.push_back(primitive);
  geometry_msgs::msg::Pose pose;
  pose.orientation.w = 1;
  box.primitive_poses.push_back(pose);
  initial.world.collision_objects.push_back(box);
  ASSERT_TRUE(scene.setPlanningSceneDiffMsg(initial));
  EXPECT_TRUE(scene.getWorld()->hasObject("scan_bbox"));

  Response voxels;
  preentend_perception::collision_voxels(request(), voxels);
  moveit_msgs::msg::PlanningScene final_scene;
  final_scene.is_diff = true;
  final_scene.robot_state.is_diff = true;
  box.operation = box.REMOVE;
  final_scene.world.collision_objects.push_back(box);
  final_scene.world.octomap.header.frame_id = "world";
  final_scene.world.octomap.origin.orientation.w = 1;
  final_scene.world.octomap.octomap = voxels.octomap;
  ASSERT_TRUE(scene.setPlanningSceneDiffMsg(final_scene));
  EXPECT_FALSE(scene.getWorld()->hasObject("scan_bbox"));
  EXPECT_TRUE(scene.getWorld()->hasObject(planning_scene::PlanningScene::OCTOMAP_NS));
  auto & state = scene.getCurrentStateNonConst();
  state.setToDefaultValues();
  state.update();
  EXPECT_TRUE(scene.isStateColliding(state));
  state.setVariablePosition("probe_x", 1.0);
  state.update();
  EXPECT_FALSE(scene.isStateColliding(state));

  initial.world.octomap.octomap.id = "cleared";
  ASSERT_TRUE(scene.setPlanningSceneDiffMsg(initial));
  EXPECT_TRUE(scene.getWorld()->hasObject("scan_bbox"));
  EXPECT_FALSE(scene.getWorld()->hasObject(planning_scene::PlanningScene::OCTOMAP_NS));
}

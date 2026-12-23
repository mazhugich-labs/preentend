"""Conservative outer approximation of the scanned vehicle with the shared clearance."""
import numpy as np
from scipy.spatial import ConvexHull, HalfspaceIntersection
from geometry_msgs.msg import Point, Pose
from moveit_msgs.msg import CollisionObject, PlanningSceneComponents
from moveit_msgs.srv import ApplyPlanningScene, GetPlanningScene
from shape_msgs.msg import Mesh, MeshTriangle, SolidPrimitive

from .scan_geometry import collision_points
from .wash_cell import CAR_BUFFER_M, WALL_POSITIONS, WALL_SIZE, envelope_halfspaces


def envelope(points, padding=CAR_BUFFER_M):
    planes, interior = envelope_halfspaces(points, padding)
    vertices = HalfspaceIntersection(planes, interior).intersections
    boundary = ConvexHull(vertices)
    faces = boundary.simplices.copy()
    a, b, c = vertices[faces].transpose(1, 0, 2)
    reverse = (np.cross(b-a, c-a) * boundary.equations[:, :3]).sum(axis=1) < 0
    faces[reverse] = faces[reverse, ::-1]
    return vertices, faces


def check_opposite_links(node, call):
    request = GetPlanningScene.Request()
    request.components.components = PlanningSceneComponents.ALLOWED_COLLISION_MATRIX
    client = node.create_client(GetPlanningScene, "/get_planning_scene")
    matrix = call(node, client, request).scene.allowed_collision_matrix
    for i, first in enumerate(matrix.entry_names):
        if first.startswith("left_"):
            for j, other in enumerate(matrix.entry_names):
                if other.startswith("right_"):
                    matrix.entry_values[i].enabled[j] = False
                    matrix.entry_values[j].enabled[i] = False
    return matrix


# Leave the Gazebo contact sensor at 15 cm and plan outside a larger hull.
PLANNING_BUFFER_M = CAR_BUFFER_M + .05


def install(node, prepared_dir, call, floor_z=0., padding=PLANNING_BUFFER_M):
    points = collision_points(prepared_dir)
    vertices, faces = envelope(points, padding)
    mesh = Mesh(vertices=[Point(x=x, y=y, z=z) for x, y, z in vertices],
                triangles=[MeshTriangle(vertex_indices=f.tolist()) for f in faces])
    obj = CollisionObject(id="car", meshes=[mesh], operation=CollisionObject.ADD)
    obj.header.frame_id = "world"
    obj.pose.orientation.w = 1.
    pose = Pose()
    pose.orientation.w = 1.
    obj.mesh_poses = [pose]
    req = ApplyPlanningScene.Request()
    req.scene.is_diff = True
    req.scene.robot_state.is_diff = True
    floor = CollisionObject(id="wash_floor", operation=CollisionObject.ADD)
    floor.header.frame_id = "world"
    floor.pose.orientation.w = 1.
    floor.primitives = [SolidPrimitive(type=SolidPrimitive.BOX, dimensions=[100., 100., .1])]
    floor_pose = Pose()
    floor_pose.orientation.w = 1.
    floor_pose.position.z = floor_z - .0501
    floor.primitive_poses = [floor_pose]
    walls = []
    for index, xyz in enumerate(WALL_POSITIONS):
        wall = CollisionObject(id=f"wash_wall_{index}", operation=CollisionObject.ADD)
        wall.header.frame_id = "world"
        wall.pose.orientation.w = 1.
        wall.primitives = [SolidPrimitive(type=SolidPrimitive.BOX, dimensions=list(WALL_SIZE))]
        pose = Pose(position=Point(x=xyz[0], y=xyz[1], z=xyz[2]))
        pose.orientation.w = 1.
        wall.primitive_poses = [pose]
        walls.append(wall)
    req.scene.world.collision_objects = [obj, floor, *walls]
    req.scene.allowed_collision_matrix = check_opposite_links(node, call)
    client = node.create_client(ApplyPlanningScene, "/apply_planning_scene")
    if not call(node, client, req).success:
        raise RuntimeError("MoveIt rejected the padded scan mesh")
    return envelope_halfspaces(points, padding + .02)[0]

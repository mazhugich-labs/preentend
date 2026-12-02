"""ROS entry point for the scan-to-mesh stage of the trajectory planner."""

from pathlib import Path
from time import perf_counter

import rclpy
from preentend_interfaces.srv import BuildVehicleModel
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node

from .vehicle_model import DEFAULT_VOXEL_M, build_vehicle_model


class TrajectoryPlanner(Node):
    def __init__(self):
        super().__init__("trajectory_planner")
        self.scan_file = self.declare_parameter("scan_file", "").value
        self.mesh_file = self.declare_parameter("mesh_file", "").value
        self.voxel_m = self.declare_parameter("voxel_m", DEFAULT_VOXEL_M).value
        if not self.scan_file:
            self.create_service(BuildVehicleModel, "~/build_vehicle_model", self._build_requested_model)

    def build(self, scan, output=None):
        output = output if output is not None else scan.with_name("vehicle_mesh.ply")
        started = perf_counter()
        vertices, faces = build_vehicle_model(scan, output, self.voxel_m)
        elapsed = perf_counter() - started
        self.get_logger().info(f"Saved {output} ({vertices} vertices, {faces} triangles) in {elapsed:.3f} s")
        return output, elapsed

    def _build_requested_model(self, request, response):
        try:
            if not request.scan_file:
                raise ValueError("scan_file is required")
            output, response.build_s = self.build(Path(request.scan_file))
        except Exception as error:
            response.message = str(error)
            self.get_logger().error(f"Model build failed: {error}")
            return response
        response.success = True
        response.mesh_file = str(output)
        return response


def main(args=None):
    rclpy.init(args=args)
    node = TrajectoryPlanner()
    try:
        if node.scan_file:
            scan = Path(node.scan_file)
            output = Path(node.mesh_file) if node.mesh_file else None
            node.build(scan, output)
        else:
            rclpy.spin(node)
        return 0
    except (OSError, ValueError) as error:
        node.get_logger().error(str(error))
        return 1
    except (KeyboardInterrupt, ExternalShutdownException):
        return 0
    finally:
        node.destroy_node()
        rclpy.try_shutdown()

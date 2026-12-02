"""ROS 2 entry point for a single scan preparation run."""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
import rclpy
from rclpy.node import Node

from .prepare import prepare


def main(args=None):
    rclpy.init(args=args)
    node = Node("prepare_vehicle_scan")
    try:
        share = Path(get_package_share_directory("preentend_wash"))
        source = node.declare_parameter("scan_file", "").value
        config = node.declare_parameter("config_file", str(share / "config" / "simulation.yaml")).value
        output = node.declare_parameter("output_dir", "").value
        if not source or not output:
            raise ValueError("scan_file and output_dir are required")
        report = prepare(Path(source), Path(config), Path(output))
        node.get_logger().info(f"Prepared {report['surface_voxels']} surface samples in {output}")
        return 0
    except (ValueError, OSError) as error:
        node.get_logger().error(str(error))
        return 1
    finally:
        node.destroy_node()
        rclpy.try_shutdown()

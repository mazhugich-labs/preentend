"""ROS paths and RViz preview conversion. No connections are added between segments."""
from geometry_msgs.msg import Point, Pose, PoseStamped, Quaternion, Vector3
from nav_msgs.msg import Path
from std_msgs.msg import Header
from visualization_msgs.msg import Marker, MarkerArray
from preentend_planner.msg import SurfacePath


def ros_pose(value):
    return Pose(position=Point(**dict(zip(('x','y','z'), value['position']))),
                orientation=Quaternion(**dict(zip(('x','y','z','w'), value['orientation_xyzw']))))


def header_for(plan):
    header = Header(frame_id=plan['frame_id'])
    header.stamp.sec, header.stamp.nanosec = plan['stamp']['sec'], plan['stamp']['nanosec']
    return header


def paths_for(plan, check=lambda: None):
    header = header_for(plan)
    result = []
    for path in plan['trajectories']:
        poses = []
        for index, (position, orientation) in enumerate(zip(path['positions'], path['orientations_xyzw'])):
            if index % 1024 == 0:
                check()
            poses.append(PoseStamped(header=header, pose=ros_pose({'position': position, 'orientation_xyzw': orientation})))
        result.append(SurfacePath(pattern=path['pattern'], stroke_index=path['stroke_index'],
                                  segment_index=path['segment_index'], path=Path(header=header, poses=poses)))
    return result


def markers_for(plan, check=lambda: None):
    # DELETEALL prevents stale segments from previous, longer plans persisting in RViz.
    markers = [Marker(action=Marker.DELETEALL)]
    header = header_for(plan)
    boxes = [('fitted_box', plan['fitted_box'])]+[(p['name'], p['box']) for p in plan['pattern_boxes']]
    for name, box in boxes:
        check()
        marker = Marker(header=header, ns='pattern_boxes', id=len(markers), type=Marker.CUBE, action=Marker.ADD,
                        pose=ros_pose(box), scale=Vector3(**dict(zip(('x','y','z'), box['size']))))
        marker.color.r, marker.color.g, marker.color.b, marker.color.a = 0.2, 0.6, 1.0, 0.08
        marker.text = name
        markers.append(marker)
    roles = {p['name']: p.get('role') for p in plan['pattern_boxes']}
    palette = [(0.0, 0.47, 0.73), (0.93, 0.47, 0.2), (0.13, 0.53, 0.2), (0.67, 0.2, 0.47)]
    colors = {name: palette[index % len(palette)] for index, (name, _box) in enumerate(boxes)}
    for path in plan['trajectories']:
        check()
        marker = Marker(header=header, ns=path['pattern'], id=len(markers), type=Marker.LINE_STRIP,
                        action=Marker.ADD, scale=Vector3(x=0.008))
        marker.pose.orientation.w = 1.
        role = roles.get(path['pattern'])
        color = {'start': palette[0], 'hidden': palette[1], 'end': palette[2]}.get(role, colors[path['pattern']])
        marker.color.r, marker.color.g, marker.color.b = color
        marker.color.a = 1.
        for index, point in enumerate(path['positions']):
            if index % 1024 == 0:
                check()
            marker.points.append(Point(**dict(zip(('x','y','z'), point))))
        markers.append(marker)
    return MarkerArray(markers=markers)

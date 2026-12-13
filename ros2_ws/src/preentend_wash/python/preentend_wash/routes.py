"""Bottom-to-top, phase-synchronized serpentine routes from successful surface plans."""
import copy
import numpy as np
from scipy.spatial.transform import Rotation, Slerp


def _arrays(path):
    p,q = np.asarray(path['positions'],float),np.asarray(path['orientations_xyzw'],float)
    if p.ndim!=2 or p.shape[1]!=3 or q.shape!=(len(p),4) or len(p)<2 or not np.isfinite(p).all() or not np.isfinite(q).all():
        raise ValueError('Surface paths need finite positions and quaternions')
    if not np.allclose(np.linalg.norm(q,axis=1),1.,atol=1e-5):
        raise ValueError('Surface path quaternions must be unit length')
    return p,q


def _length(p,q,spacing,angular):
    distance=np.linalg.norm(np.diff(p,axis=0),axis=1)/spacing
    angle=(Rotation.from_quat(q[:-1]).inv()*Rotation.from_quat(q[1:])).magnitude()/angular
    return np.r_[0.,np.cumsum(np.maximum(distance,angle))]


def _sample(p,q,t,count):
    keep=np.r_[True,np.diff(t)>1e-10]
    p,q,t=p[keep],q[keep],t[keep]
    if len(t)==1:
        return np.tile(p[0],(count,1)),np.tile(q[0],(count,1))
    samples=np.linspace(0.,t[-1],count)
    return np.column_stack([np.interp(samples,t,p[:,i]) for i in range(3)]),Slerp(t,Rotation.from_quat(q))(samples).as_quat()


def path_tangents(positions):
    """Arc-length derivative; repeated stationary points inherit the moving tangent."""
    p=np.asarray(positions,float)
    keep=np.r_[True,np.linalg.norm(np.diff(p,axis=0),axis=1)>1e-10]
    unique=p[keep]
    if len(unique)<2:
        raise ValueError('A tangent-aligned wash pass needs translational motion')
    distance=np.r_[0.,np.cumsum(np.linalg.norm(np.diff(unique,axis=0),axis=1))]
    tangent=np.gradient(unique,distance,axis=0)
    lengths=np.linalg.norm(tangent,axis=1)
    if np.any(lengths<1e-10):
        raise ValueError('Path reverses direction within a wash pass; split it at the stop')
    tangent/=lengths[:,None]
    return tangent[np.cumsum(keep)-1]


def align_tcp_y(positions,quaternions,tcp_rotation):
    """Positive TCP Y follows travel; preserve the closest feasible spray direction.

    Tangent and spray direction must be perpendicular for the default sprayer. For
    other mounts, preserve their calibrated mutual angle. The positions never move.
    """
    tangent=path_tangents(positions)
    mount=Rotation.from_euler('xyz',tcp_rotation)
    spray=mount.inv().apply([0.,0.,1.])
    local_y=np.array([0.,1.,0.])
    perpendicular=spray-np.dot(spray,local_y)*local_y
    if np.linalg.norm(perpendicular)<1e-8:
        raise ValueError('TCP spray axis cannot be parallel to TCP Y in tangent mode')
    perpendicular/=np.linalg.norm(perpendicular)
    reference=Rotation.from_quat(quaternions).apply(spray)
    normal=reference-np.sum(reference*tangent,axis=1)[:,None]*tangent
    length=np.linalg.norm(normal,axis=1)
    if np.any(length<1e-6):
        raise ValueError('Spray direction is parallel to travel; tangent orientation is ambiguous')
    normal/=length[:,None]
    local=np.column_stack([local_y,perpendicular,np.cross(local_y,perpendicular)])
    world=np.stack([tangent,normal,np.cross(tangent,normal)],axis=2)
    return Rotation.from_matrix(world@local.T).as_quat()


def merge_routes(plan,robot_sides=('left','right'),front='start',spacing=.02,angular=.05,
                 tolerance=1e-5,limit=20000,check=lambda:None,tcp_rotation=(0.,0.,0.),tcp_y_tangent=False):
    if set(robot_sides)!={'left','right'} or front not in ('start','end'):
        raise ValueError('Assign one robot per vehicle side and choose front start/end')
    if not np.isfinite([spacing,angular,tolerance]).all() or min(spacing,angular,tolerance)<=0 or not 2<=limit<=100000:
        raise ValueError('Invalid wash route sampling limits')
    correction=np.asarray(tcp_rotation,float)
    if correction.shape!=(3,) or not np.isfinite(correction).all():
        raise ValueError('TCP rotation must contain three finite RPY angles')
    mount=Rotation.from_euler('xyz',correction)
    boxes={p['name']:p for p in plan['pattern_boxes']}
    groups={side:[] for side in robot_sides}
    seen=set()
    for path in plan['trajectories']:
        check()
        name=path['pattern']; metadata=boxes[name]
        if metadata.get('family')!='mirrored_longitudinal' or metadata.get('side') not in groups:
            raise ValueError('Wash requires mirrored longitudinal surface paths')
        if name in seen or path.get('stroke_index',0)!=0:
            raise ValueError('Wash cannot bridge unresolved surface segments; repair the plan first')
        seen.add(name)
        p,q=_arrays(path)
        groups[metadata['side']].append((float(metadata['angle_from_ground']),name,p,q))
    for side in groups:
        groups[side].sort(key=lambda value:value[0],reverse=True)
        if not groups[side]:
            raise ValueError('Missing wash paths for '+side)
    angles=[[p[0] for p in groups[side]] for side in robot_sides]
    if len(angles[0])!=len(angles[1]) or not np.allclose(*angles,atol=1e-8):
        raise ValueError('Both sides need the same bottom-to-top pattern phases')
    if not np.isclose(angles[0][0],np.pi/2,atol=1e-8) or not np.isclose(angles[0][-1],0.,atol=1e-8):
        raise ValueError('Wash needs both bottom and top boundary paths')
    routes=[dict(pattern='robot_%d_wash'%(i+1),stroke_index=0,segment_index=0,
                 positions=[],orientations_xyzw=[],phases=[]) for i in range(2)]
    count=0
    for phase in range(len(angles[0])):
        check()
        entries=[]
        for side in robot_sides:
            angle,name,p,q=groups[side][phase]
            reverse=(phase%2==1) != (front=='end')
            p,q=(p[::-1],q[::-1]) if reverse else (p,q)
            q=(Rotation.from_quat(q)*mount).as_quat()
            entries.append((name,p,q))
        lengths=[_length(p,align_tcp_y(p,q,correction) if tcp_y_tangent else q,spacing,angular)
                 for _name,p,q in entries]
        required=np.ceil(max(t[-1] for t in lengths))+1
        if not np.isfinite(required) or required>limit:
            raise ValueError('Merged wash routes exceed max_waypoints')
        samples=max(2,int(required))
        # Recompute tangents on the final sampled positions, before constructing
        # endpoint turns. Reversal and unequal source spacing are already resolved.
        sampled=[]
        for (name,p,q),length in zip(entries,lengths):
            positions,quaternions=_sample(p,q,length,samples)
            if tcp_y_tangent:
                quaternions=align_tcp_y(positions,quaternions,correction)
            sampled.append((name,positions,quaternions))
        entries=sampled
        if phase:
            turns=[]
            for route,(_name,p,q) in zip(routes,entries):
                previous=np.asarray(route['positions'][-1])
                if np.linalg.norm(previous-p[0])>tolerance:
                    raise ValueError('Adjacent wash paths do not share an endpoint')
                previous_q=np.asarray(route['orientations_xyzw'][-1])
                angle=(Rotation.from_quat(previous_q).inv()*Rotation.from_quat(q[0])).magnitude()
                turns.append((previous,previous_q,q[0],angle))
            steps=max(1,int(np.ceil(max(t[3] for t in turns)/angular)))
            if count+steps>limit:
                raise ValueError('Merged wash routes exceed max_waypoints')
            for route,(point,q0,q1,_angle) in zip(routes,turns):
                quaternions=Slerp([0.,1.],Rotation.from_quat([q0,q1]))(np.linspace(0.,1.,steps+1)[1:]).as_quat()
                route['phases'].append(dict(kind='turn',start=count-1,end=count+steps-1))
                route['positions'].extend(np.tile(point,(steps,1)).tolist())
                route['orientations_xyzw'].extend(quaternions.tolist())
            count+=steps
        skip=1 if phase else 0
        if count+samples-skip>limit:
            raise ValueError('Merged wash routes exceed max_waypoints')
        for route,(name,positions,quaternions) in zip(routes,entries):
            route['phases'].append(dict(kind='wash',pattern=name,angle_from_ground=angles[0][phase],
                start=count-skip,end=count+samples-skip-1))
            route['positions'].extend(positions[skip:].tolist())
            route['orientations_xyzw'].extend(quaternions[skip:].tolist())
        count+=samples-skip
    for route in routes:
        q=np.asarray(route['orientations_xyzw'])
        for i in range(1,len(q)):
            if np.dot(q[i-1],q[i])<0.:
                q[i]*=-1.
        route['orientations_xyzw']=q.tolist()
    return dict(frame_id=plan['frame_id'],stamp=copy.deepcopy(plan['stamp']),program=plan.get('program',''),
                trajectories=routes,robot_sides=list(robot_sides),front_endpoint=front,
                tcp_rotation_rpy=list(map(float,tcp_rotation)),tcp_y_tangent=bool(tcp_y_tangent),waypoint_count=count)


def apply_axial_rotations(routes,rotations,tcp_rotation):
    """Record the feasible tool roll without changing a point or its spray direction."""
    if len(rotations)!=2:
        raise ValueError('IK must return axial rotations for both robots')
    result=copy.deepcopy(routes)
    axis=Rotation.from_euler('xyz',tcp_rotation).inv().apply([0.,0.,1.])
    for path,angles in zip(result['trajectories'],rotations):
        angles=np.asarray(angles,float)
        if angles.shape!=(len(path['positions']),) or not np.isfinite(angles).all():
            raise ValueError('IK axial rotations must match every Cartesian waypoint')
        if result.get('tcp_y_tangent') and np.any(np.abs(np.arctan2(np.sin(angles),np.cos(angles)))>1e-8):
            raise ValueError('IK axial rotation violates locked TCP Y tangent orientation')
        q=(Rotation.from_quat(path['orientations_xyzw'])*Rotation.from_rotvec(angles[:,None]*axis)).as_quat()
        for i in range(1,len(q)):
            if np.dot(q[i-1],q[i])<0.:
                q[i]*=-1.
        path['orientations_xyzw']=q.tolist()
        path['axial_rotations']=angles.tolist()
    result['axial_rotation_axis']=axis.tolist()
    return result


def pass_ranges(routes,reposition=True):
    """Return synchronized washing strokes; transfers are planned in joint space."""
    if not reposition:
        return [(0,routes['waypoint_count']-1)]
    phases=[[(p['start'],p['end']) for p in path['phases'] if p['kind']=='wash']
            for path in routes['trajectories']]
    if len(phases)!=2 or not phases[0] or phases[0]!=phases[1]:
        raise ValueError('Both robots need matching wash pass ranges')
    count=routes['waypoint_count']
    if any(not (0<=start<end<count) for start,end in phases[0]):
        raise ValueError('Invalid wash pass range')
    return phases[0]

"""Shared tool positions on extensions of a longitudinal family's source line."""
import copy
import numpy as np
from .geometry import orientations
from .patterns import positive


def endpoint_settings(value):
    if value is None:
        return None
    allowed = {'method','extension', 'blend_distance', 'point_spacing', 'clearance',
               'normal_smoothing_distance','max_standoff_increase','section_tolerance'}
    allowed.add('position_smoothing_distance')
    if not isinstance(value, dict) or set(value)-allowed:
        raise ValueError('shared_endpoints expects '+', '.join(sorted(allowed)))
    result = dict(method='extension',extension=.6, blend_distance=.4, point_spacing=.02, clearance=.1,
                  normal_smoothing_distance=.04,position_smoothing_distance=.03,
                  max_standoff_increase=.3,section_tolerance=1e-6)
    result.update(value)
    for key, item in result.items():
        if key!='method':
            positive(item, 'shared_endpoints.'+key)
    if result['method'] not in ('extension','mesh_section'):
        raise ValueError('shared_endpoints.method must be extension or mesh_section')
    if result['extension'] <= result['clearance']:
        raise ValueError('shared_endpoints.extension must exceed clearance')
    return result


def smoothstep(t):
    t = np.clip(t, 0., 1.)
    return t*t*t*(10.+t*(-15.+6.*t))


def align_shared_endpoints(paths, specs, options, projector, limit, check=lambda: None):
    """Modify outermost segments only; retain any unresolved interior path gaps."""
    settings = endpoint_settings(options)
    if settings is None:
        return paths, None
    if settings['method']=='mesh_section':
        from .mesh_endpoints import align_mesh_endpoints
        return align_mesh_endpoints(paths,specs,settings,projector,limit,check)
    result = copy.deepcopy(paths)
    spec_by_name = {s.name:s for s in specs}
    shared, reports, source_lines = {}, [], {}
    for spec in specs:
        check()
        if spec.metadata.get('family') != 'mirrored_longitudinal' or spec.tool['normal_constraint'] != 'ray_plane':
            raise ValueError('shared_endpoints requires a mirrored longitudinal family with ray_plane normals')
        source = np.asarray(spec.metadata['source_line'])
        side = spec.metadata['side']
        if side not in shared:
            axis = spec.rotation[:, 0]
            shared[side] = dict(start=(source[0]-settings['extension']*axis).tolist(),
                                end=(source[1]+settings['extension']*axis).tolist())
            source_lines[side] = source
        elif not np.allclose(source, source_lines[side], atol=1e-8, rtol=0.):
            raise ValueError('Paths on the same side must share the original source line')
        matching = [i for i,p in enumerate(result) if p['pattern']==spec.name]
        if not matching:
            continue
        if any(result[i]['stroke_index'] != 0 for i in matching):
            raise ValueError('shared_endpoints requires one source stroke per longitudinal pattern')
        first, last = matching[0], matching[-1]
        for index in dict.fromkeys((first,last)):
            path = result[index]
            available = limit-sum(len(p['positions']) for i,p in enumerate(result) if i!=index)
            result[index], report = _align(path, spec_by_name[path['pattern']], shared[side],
                settings, projector, index==first, index==last, available, check)
            reports.append(dict(pattern=spec.name, segment_index=path['segment_index'], **report))
    return result, dict(sides=shared, config=settings, paths=reports)


def _align(path, spec, anchors, options, projector, left, right, limit, check):
    axes, origin = spec.rotation, spec.origin
    original = np.asarray(path['positions'])
    local = (original-origin)@axes
    x, height = local[:,0], local[:,2]
    if np.ptp(local[:,1]) > 1e-6 or np.any(np.diff(x) <= 1e-9):
        raise ValueError('shared_endpoints requires increasing planar paths; enable PlanarEnvelope first')
    start = (np.asarray(anchors['start'])-origin)@axes
    end = (np.asarray(anchors['end'])-origin)@axes
    source = (np.asarray(spec.metadata['source_line'])-origin)@axes
    clearance = max(options['clearance'], spec.tool['offset_z'])
    if options['extension'] <= clearance:
        raise ValueError('shared_endpoints.extension must exceed tool standoff/clearance')
    blend = options['blend_distance']
    step = min(options['point_spacing'], .4*spec.projection['max_jump'], clearance/4)
    a, b = start[0] if left else x[0], end[0] if right else x[-1]
    gate_left, gate_right = source[0,0]-clearance, source[1,0]+clearance
    if (left and not a < gate_left < x[0]) or (right and not x[-1] < gate_right < b):
        raise ValueError('Shared endpoints do not bracket the projected path')
    count = np.ceil((b-a)/min(step/4, blend/40))+1
    if not np.isfinite(count) or count > min(10*limit, 1000000):
        raise ValueError('Shared endpoint sampling exceeds max_waypoints')
    dense = np.linspace(a,b,max(3,int(count)))
    base = np.interp(dense,x,height)
    weight_left = 1.-smoothstep((dense-x[0])/blend) if left else np.zeros(len(dense))
    weight_right = smoothstep((dense-(x[-1]-blend))/blend) if right else np.zeros(len(dense))
    guard_left = float(height[x <= x[0]+blend].max())
    guard_right = float(height[x >= x[-1]-blend].max())
    target = clearance+min(step/4,.005)
    minimum = float('inf')
    for attempt in range(10):
        check()
        # Inside the sampled profile, only lift: never average toward the vehicle.
        h = base+weight_left*np.maximum(0.,guard_left-base)+weight_right*np.maximum(0.,guard_right-base)
        if left:
            mask = dense < gate_left
            h[mask] = guard_left*smoothstep((dense[mask]-a)/(gate_left-a))
        if right:
            mask = dense > gate_right
            h[mask] = guard_right*(1.-smoothstep((dense[mask]-gate_right)/(b-gate_right)))
        points = origin+np.column_stack((dense,np.zeros(len(dense)),h))@axes.T
        modified = ((dense < x[0]+blend) if left else np.zeros(len(dense),bool)) | (
                    (dense > x[-1]-blend) if right else np.zeros(len(dense),bool))
        distances = projector.distances(points[modified],check)
        minimum = float(distances.min())
        bad = distances < target-1e-6
        if not bad.any():
            break
        bad_x = dense[modified][bad]
        # Raising the cap preserves planarity, anchors and the original inner profile.
        lift = max(.05, float(target-distances.min())*2.)
        if left and np.any(bad_x < x[0]+blend):
            guard_left += lift
        if right and np.any(bad_x > x[-1]-blend):
            guard_right += lift
    else:
        raise ValueError(spec.name+': shared endpoint transition could not satisfy mesh clearance; '
                         'increase extension or blend_distance')
    distance = np.r_[0.,np.cumsum(np.linalg.norm(np.diff(points,axis=0),axis=1))]
    output_count = np.ceil(distance[-1]/(.9*step))+1
    if not np.isfinite(output_count) or output_count > limit:
        raise ValueError('Shared endpoint transitions exceed max_waypoints')
    samples = np.linspace(0.,distance[-1],max(3,int(output_count)))
    sample_x = np.interp(samples,distance,dense)
    sample_h = np.interp(samples,distance,h)
    positions = origin+np.column_stack((sample_x,np.zeros(len(samples)),sample_h))@axes.T
    if left:
        positions[0] = anchors['start']
    if right:
        positions[-1] = anchors['end']
    derivative = np.gradient(sample_h,sample_x)
    if left:
        derivative[0] = 0.
    if right:
        derivative[-1] = 0.
    normals = np.column_stack((-derivative,np.zeros(len(samples)),np.ones(len(samples))))@axes.T
    normals /= np.linalg.norm(normals,axis=1)[:,None]
    if np.any(np.linalg.norm(np.diff(positions,axis=0),axis=1) > spec.projection['max_jump']+1e-8):
        raise ValueError('Shared endpoint transition exceeds max_jump')
    if np.any(np.einsum('ij,ij->i',normals[1:],normals[:-1]) < np.cos(spec.projection['max_normal_angle'])-1e-8):
        raise ValueError('Shared endpoint orientation changes too quickly; increase extension or blend_distance')
    insertion = np.clip(np.searchsorted(x,sample_x),0,len(x)-1)
    previous = np.maximum(0,insertion-1)
    nearest = np.where(abs(x[previous]-sample_x)<=abs(x[insertion]-sample_x),previous,insertion)
    output = copy.deepcopy(path)
    for field in ('surface_points','surface_normals','source_segment_indices','source_waypoint_indices'):
        if field in path:
            output[field] = np.asarray(path[field])[nearest].tolist()
    output.update(positions=positions.tolist(),tool_normals=normals.tolist(),
        orientations_xyzw=orientations(positions,normals,axes,spec.tool['orientation'],spec.tool['roll']).tolist(),
        inferred=np.ones(len(samples),dtype=bool).tolist(),
        shared_start=bool(left), shared_end=bool(right))
    return output, dict(start_aligned=bool(left),end_aligned=bool(right),
        input_waypoints=len(original),output_waypoints=len(positions),
        minimum_checked_mesh_clearance=minimum,clearance_attempts=attempt+1)

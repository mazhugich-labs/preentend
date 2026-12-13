"""Endpoint connectors traced on triangle/plane intersections, with tool standoff."""
import copy
import numpy as np
from scipy.ndimage import gaussian_filter1d
from scipy.sparse import csr_matrix
from scipy.sparse.csgraph import dijkstra
from .geometry import orientations


def ease(t):
    t = np.clip(t,0.,1.)
    return t*t*t*(10.+t*(-15.+6.*t))


class MeshSection:
    """The mesh section in the outward half of a longitudinal pattern's ray plane."""
    def __init__(self, projector, spec, tolerance, check):
        self.projector = projector
        self.origin, self.axes, self.tolerance = spec.origin, spec.rotation, tolerance
        self.points, self.normals, self.edges, self.lookup = [], [], {}, {}
        vertices, triangles = projector.vertices, projector.triangles
        signed = (vertices-self.origin)@self.axes[:,1]
        distances = signed[triangles]
        selected = np.flatnonzero((distances.min(axis=1)<=tolerance)&(distances.max(axis=1)>=-tolerance))
        for count,index in enumerate(selected):
            if count%2048==0:
                check()
            ids = triangles[index]
            cuts = []
            for i,j in ((0,1),(1,2),(2,0)):
                a,b = ids[i],ids[j]
                da,db = signed[a],signed[b]
                if abs(da)<=tolerance:
                    cuts.append((vertices[a],projector.normals[a]))
                if da*db<0.:
                    t = da/(da-db)
                    cuts.append((vertices[a]+t*(vertices[b]-vertices[a]),
                                 projector.normals[a]+t*(projector.normals[b]-projector.normals[a])))
            unique = []
            for point,normal in cuts:
                if not any(np.linalg.norm(point-p)<tolerance for p,_n in unique):
                    unique.append((point,normal))
            if len(unique)<2:
                continue
            # Coplanar triangles contribute their boundary edges, which remain on the mesh.
            pairs = [(0,1)] if len(unique)==2 else [(0,1),(1,2),(2,0)]
            for i,j in pairs:
                a,na = unique[i]
                b,nb = unique[j]
                za,zb = np.dot(a-self.origin,self.axes[:,2]),np.dot(b-self.origin,self.axes[:,2])
                if za < -tolerance and zb < -tolerance:
                    continue
                if min(za,zb)<0. and max(za,zb)>0.:
                    t = za/(za-zb)
                    p,n = a+t*(b-a),na+t*(nb-na)
                    if za<0.:
                        a,na = p,n
                    else:
                        b,nb = p,n
                ia,ib = self.add(a,na),self.add(b,nb)
                self.edge(ia,ib)
        if not self.edges:
            raise ValueError(spec.name+': mesh has no outward plane section')

    def add(self,point,normal):
        local = (point-self.origin)@self.axes
        key = tuple(np.rint(local[[0,2]]/self.tolerance).astype(np.int64))
        if key not in self.lookup:
            self.lookup[key] = len(self.points)
            self.points.append(np.asarray(point).copy())
            self.normals.append(np.asarray(normal).copy())
        return self.lookup[key]

    def edge(self,a,b):
        length = np.linalg.norm(self.points[a]-self.points[b])
        if a!=b and length>1e-12:
            key = tuple(sorted((a,b)))
            self.edges[key] = min(length,self.edges.get(key,float('inf')))
            if len(self.edges)>200000:
                raise ValueError('Mesh endpoint section exceeds graph limit; simplify the mesh')

    def insert(self,point,exact=False):
        edges = np.asarray(list(self.edges))
        vertices,normals = np.asarray(self.points),np.asarray(self.normals)
        a,b = vertices[edges[:,0]],vertices[edges[:,1]]
        delta = b-a
        t = np.clip(np.einsum('ij,ij->i',point-a,delta)/np.einsum('ij,ij->i',delta,delta),0.,1.)
        points = a+t[:,None]*delta
        index = np.argmin(np.linalg.norm(points-point,axis=1))
        if exact and np.linalg.norm(points[index]-point)>10*self.tolerance:
            raise ValueError('Common endpoint is not on a connected mesh-plane section')
        ia,ib = edges[index]
        normal = normals[ia]+t[index]*(normals[ib]-normals[ia])
        node = self.add(points[index],normal)
        self.edge(node,int(ia))
        self.edge(node,int(ib))
        return node

    def outer_point(self,x):
        edges = np.asarray(list(self.edges))
        local = (np.asarray(self.points)-self.origin)@self.axes
        a,b = local[edges[:,0]],local[edges[:,1]]
        dx = b[:,0]-a[:,0]
        valid = abs(dx)>1e-12
        t = np.zeros(len(edges))
        t[valid] = (x-a[valid,0])/dx[valid]
        valid &= (t>=0.)&(t<=1.)
        indices = np.flatnonzero(valid)
        if not len(indices):
            raise ValueError('No mesh-plane intersection at the endpoint attachment coordinate')
        z = a[:,2]+t*(b[:,2]-a[:,2])
        index = indices[np.argmax(z[indices])]
        return self.origin+self.axes@np.array([x,0.,z[index]])

    def trace(self,anchor,x,check):
        start = self.insert(anchor,exact=True)
        end = self.insert(self.outer_point(x),exact=True)
        edges = np.asarray(list(self.edges))
        weights = np.asarray(list(self.edges.values()))
        graph = csr_matrix((np.r_[weights,weights],
            (np.r_[edges[:,0],edges[:,1]],np.r_[edges[:,1],edges[:,0]])),shape=(len(self.points),len(self.points)))
        check()
        distance,previous = dijkstra(graph,directed=False,indices=start,return_predecessors=True)
        check()
        if not np.isfinite(distance[end]):
            raise ValueError('No connected mesh contour from common endpoint to projected path; repair the mesh')
        route = [end]
        while route[-1]!=start:
            if len(route)%2048==0:
                check()
            route.append(int(previous[route[-1]]))
        route.reverse()
        return np.asarray(self.points)[route],np.asarray(self.normals)[route]


def surface_anchors(spec,projector,options,check):
    source = np.asarray(spec.metadata['source_line'])
    axis = spec.rotation[:,0]
    origins = np.array([source[0]-options['extension']*axis,source[1]+options['extension']*axis])
    directions = np.array([axis,-axis])
    rays = projector.o3d.core.Tensor(np.c_[origins,directions].astype(np.float32))
    hits = projector.scene.cast_rays(rays,nthreads=2)
    depths = hits['t_hit'].numpy().astype(float)
    if not np.isfinite(depths).all():
        raise ValueError('Configured source line does not intersect the mesh at both vehicle ends')
    surface = origins+depths[:,None]*directions
    facing = np.einsum('ij,ij->i',hits['primitive_normals'].numpy(),directions)
    if (not spec.projection.get('allow_backfaces',False) and np.any(facing>=-1e-6)) or np.dot(surface[1]-surface[0],axis)<1e-5:
        raise ValueError('Mesh needs distinct outward-facing front/rear intersections on the configured source line')
    clearance = max(options['clearance'],spec.tool['offset_z'])
    offsets = np.full(2,clearance+.005)
    for _attempt in range(20):
        check()
        tool = surface-offsets[:,None]*directions
        distances = projector.distances(tool,check)
        bad = distances<clearance+.002
        if not bad.any():
            return dict(start=tool[0].tolist(),end=tool[1].tolist(),
                        start_surface=surface[0].tolist(),end_surface=surface[1].tolist())
        offsets[bad] += np.maximum(.01,clearance+.005-distances[bad])
        if offsets.max()>options['extension']:
            break
    raise ValueError('Could not place shared endpoints at mesh standoff; increase extension search limit')


def connector(section,anchor,tool_anchor,path,spec,options,body_index,clearance,limit,check):
    body = np.asarray(path['positions'])
    body_local = (body-spec.origin)@spec.rotation
    x = body_local[body_index,0]
    guide,raw_normals = section.trace(np.asarray(anchor),x,check)
    lengths = np.r_[0.,np.cumsum(np.linalg.norm(np.diff(guide,axis=0),axis=1))]
    if len(guide)<2 or lengths[-1]<1e-8:
        raise ValueError('Mesh endpoint connector has no contour length; adjust blend_distance')
    step = min(options['point_spacing'],spec.projection['max_jump']/4,clearance/4)
    count = np.ceil(lengths[-1]/step)+1
    if not np.isfinite(count) or count>limit:
        raise ValueError('Mesh endpoint connector exceeds max_waypoints')
    samples = np.linspace(0.,lengths[-1],max(3,int(count)))
    guides = np.column_stack([np.interp(samples,lengths,guide[:,i]) for i in range(3)])
    normals = np.column_stack([np.interp(samples,lengths,raw_normals[:,i]) for i in range(3)])
    mesh_normals = normals/np.maximum(np.linalg.norm(normals,axis=1)[:,None],1e-12)
    plane_normal = spec.rotation[:,1]
    # Section tangents give the actual in-plane surface normal, including on
    # coarse flat triangles whose averaged vertex normals are misleading.
    tangent = np.gradient(guides,samples,axis=0)
    normals = np.cross(plane_normal,tangent)
    normals[np.einsum('ij,ij->i',normals,mesh_normals)<0.] *= -1.
    sigma = min(options['normal_smoothing_distance']/step,max(1.,len(samples)/6))
    normals = gaussian_filter1d(normals,sigma=sigma,axis=0,mode='nearest',truncate=3.)
    norm = np.linalg.norm(normals,axis=1)
    if (norm<1e-6).any():
        raise ValueError('Mesh endpoint section has degenerate projected normals')
    normals /= norm[:,None]
    # Blend back into the existing profile over the body end of this connector.
    xs = (guides-spec.origin)@spec.rotation[:,0]
    body_positions = np.column_stack([np.interp(xs,body_local[:,0],body[:,i]) for i in range(3)])
    body_normals = np.column_stack([np.interp(xs,body_local[:,0],np.asarray(path['tool_normals'])[:,i]) for i in range(3)])
    distance_to_body = samples[-1]-samples
    width = min(options['blend_distance'],samples[-1]/2)
    blend_body = 1.-ease(distance_to_body/width)
    blend_anchor = 1.-ease(samples/width)
    normals = (1.-blend_body[:,None])*normals+blend_body[:,None]*body_normals
    normals /= np.linalg.norm(normals,axis=1)[:,None]
    positions = guides+clearance*normals
    positions = (1.-blend_body[:,None])*positions+blend_body[:,None]*body_positions
    positions += blend_anchor[:,None]*(np.asarray(tool_anchor)-positions[0])
    # Offset curves can develop tiny cusps around concave badges/bumper details.
    # Round the TCP curve locally, retaining the exact mesh guide and endpoint joins.
    position_sigma = min(options['position_smoothing_distance']/step,max(1.,len(samples)/6))
    rounded = gaussian_filter1d(positions,sigma=position_sigma,axis=0,mode='nearest',truncate=3.)
    freedom = (1.-blend_anchor)*(1.-blend_body)
    positions += freedom[:,None]*(rounded-positions)
    positions[0],positions[-1] = tool_anchor,body[body_index]
    # Only a bounded extra standoff is allowed; never replace a failed contour
    # with a floating bbox cap or a straight chord through a missing surface.
    bump = np.sin(np.pi*samples/samples[-1])**2
    lift = 0.
    for attempt in range(12):
        check()
        corrected = positions+lift*bump[:,None]*normals
        corrected[0],corrected[-1] = tool_anchor,body[body_index]
        distances = section.projector.distances(corrected,check)
        bad = distances<clearance-1e-6
        if not bad.any():
            break
        lift += max(.01,float(np.max((clearance-distances[bad])/np.maximum(.05,bump[bad]))))
        if lift>options['max_standoff_increase']:
            raise ValueError('Mesh endpoint connector needs excessive standoff; adjust blend_distance or clearance')
    else:
        raise ValueError('Mesh endpoint connector could not satisfy mesh clearance')
    return dict(positions=corrected,surface_points=guides,surface_normals=mesh_normals,
                tool_normals=normals),float(distances.min()),lift


def align_mesh_endpoints(paths,specs,options,projector,limit,check):
    result = copy.deepcopy(paths)
    shared,source_lines,reports = {},{},[]
    for spec in specs:
        check()
        if spec.metadata.get('family')!='mirrored_longitudinal' or spec.tool['normal_constraint']!='ray_plane':
            raise ValueError('Mesh shared endpoints require a mirrored longitudinal family and ray_plane normals')
        side = spec.metadata['side']
        source = np.asarray(spec.metadata['source_line'])
        if side not in shared:
            shared[side] = surface_anchors(spec,projector,options,check)
            source_lines[side] = source
        elif not np.allclose(source,source_lines[side],atol=1e-8,rtol=0.):
            raise ValueError('Paths on the same side must share the original source line')
        matching = [i for i,p in enumerate(result) if p['pattern']==spec.name]
        if not matching:
            continue
        section = MeshSection(projector,spec,options['section_tolerance'],check)
        first,last = matching[0],matching[-1]
        for index in dict.fromkeys((first,last)):
            path = result[index]
            positions = np.asarray(path['positions'])
            local = (positions-spec.origin)@spec.rotation
            if np.ptp(local[:,1])>1e-6 or np.any(np.diff(local[:,0])<=1e-9):
                raise ValueError('Mesh shared endpoints require increasing planar input paths')
            n = len(positions)
            cap_start = np.dot(np.asarray(shared[side]['start_surface'])-spec.origin,spec.rotation[:,0])
            cap_end = np.dot(np.asarray(shared[side]['end_surface'])-spec.origin,spec.rotation[:,0])
            start_x = max(local[0,0],cap_start)+options['blend_distance']
            end_x = min(local[-1,0],cap_end)-options['blend_distance']
            start_index = min(n-2,int(np.searchsorted(local[:,0],start_x))) if index==first else 0
            end_index = max(1,int(np.searchsorted(local[:,0],end_x))) if index==last else n-1
            if start_index>=end_index:
                raise ValueError('Path is too short for mesh endpoint blend_distance')
            left = right = None
            minima,lifts = [],[]
            clearance = max(options['clearance'],spec.tool['offset_z'])
            available = limit-sum(len(p['positions']) for i,p in enumerate(result) if i!=index)
            if index==first:
                left,minimum,lift = connector(section,shared[side]['start_surface'],shared[side]['start'],
                    path,spec,options,start_index,clearance,available,check)
                minima.append(minimum); lifts.append(lift)
            if index==last:
                right,minimum,lift = connector(section,shared[side]['end_surface'],shared[side]['end'],
                    path,spec,options,end_index,clearance,available,check)
                right = {key:value[::-1] for key,value in right.items()}
                minima.append(minimum); lifts.append(lift)
            output = copy.deepcopy(path)
            fields = ('positions','surface_points','surface_normals','tool_normals')
            body_slice = slice(start_index,end_index+1)
            for key in fields:
                pieces = []
                if left is not None:
                    pieces.append(left[key][:-1])
                pieces.append(np.asarray(path[key])[body_slice])
                if right is not None:
                    pieces.append(right[key][1:])
                output[key] = np.concatenate(pieces).tolist()
            prefix,suffix = (len(left['positions'])-1 if left is not None else 0),(len(right['positions'])-1 if right is not None else 0)
            for key in ('source_segment_indices','source_waypoint_indices'):
                if key in path:
                    output[key] = np.r_[np.full(prefix,-1),np.asarray(path[key])[body_slice],np.full(suffix,-1)].astype(int).tolist()
            size = len(output['positions'])
            if sum(len(p['positions']) for i,p in enumerate(result) if i!=index)+size>limit:
                raise ValueError('Mesh endpoint connectors exceed max_waypoints')
            normals = np.asarray(output['tool_normals'])
            if np.any(np.linalg.norm(np.diff(output['positions'],axis=0),axis=1)>spec.projection['max_jump']+1e-8):
                raise ValueError('Mesh endpoint connector exceeds max_jump; reduce point_spacing')
            if np.any(np.einsum('ij,ij->i',normals[1:],normals[:-1])<np.cos(spec.projection['max_normal_angle'])-1e-8):
                raise ValueError('Mesh endpoint normals change too quickly; increase normal_smoothing_distance')
            output.update(orientations_xyzw=orientations(np.asarray(output['positions']),normals,
                spec.rotation,spec.tool['orientation'],spec.tool['roll']).tolist(),
                inferred=np.ones(size,dtype=bool).tolist(),shared_start=index==first,shared_end=index==last,
                endpoint_sections={key:{field:value.tolist() for field,value in part.items()}
                    for key,part in [('start',left),('end',right)] if part is not None})
            result[index] = output
            reports.append(dict(pattern=spec.name,segment_index=path['segment_index'],
                input_waypoints=n,output_waypoints=size,minimum_checked_mesh_clearance=min(minima),
                maximum_extra_standoff=max(lifts),section_edges=len(section.edges)))
    return result,dict(sides=shared,config=options,paths=reports)

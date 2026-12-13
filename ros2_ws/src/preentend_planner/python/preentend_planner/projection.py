"""Nearest mesh ray hits and independently selectable surface normal interpolation."""
import numpy as np


class MeshProjector:
    def __init__(self, mesh):
        import open3d as o3d
        self.o3d = o3d
        self.mesh = mesh
        mesh.compute_vertex_normals()
        self.vertices = np.asarray(mesh.vertices)
        self.triangles = np.asarray(mesh.triangles)
        self.normals = np.asarray(mesh.vertex_normals)
        self.components = np.asarray(mesh.cluster_connected_triangles()[0])
        self.scene = o3d.t.geometry.RaycastingScene(nthreads=2)
        self.scene.add_triangles(o3d.t.geometry.TriangleMesh.from_legacy(mesh))

    def distances(self, points, check=lambda: None):
        result = []
        for start in range(0,len(points),4096):
            check()
            samples = self.o3d.core.Tensor(np.asarray(points[start:start+4096],dtype=np.float32))
            result.append(self.scene.compute_distance(samples,nthreads=2).numpy().astype(float))
        return np.concatenate(result) if result else np.empty(0)

    def project(self, drawing, axes, depth, settings, check=lambda: None, origin_shift=0.0):
        count = len(drawing)
        points, normals = np.zeros((count, 3)), np.zeros((count, 3))
        valid = np.zeros(count, dtype=bool)
        components = np.full(count, -1, dtype=int)
        reasons = {'no_hit': 0, 'outside_depth': 0, 'backface_or_grazing': 0, 'invalid_normal': 0}
        outward = axes[:, 2]
        epsilon = 1e-5
        for start in range(0, count, 4096):
            check()
            end = min(start+4096, count)
            # Move only the numerical ray origins, preserving the original drawing endpoints.
            origins = drawing[start:end]+outward*(origin_shift+epsilon)
            rays = np.c_[origins, np.tile(-outward, (end-start, 1))].astype(np.float32)
            hits = self.scene.cast_rays(self.o3d.core.Tensor(rays), nthreads=2)
            distance = hits['t_hit'].numpy().astype(float)
            finite = np.isfinite(distance)
            in_depth = finite & (distance >= 0) & (distance <= depth+epsilon)
            reasons['no_hit'] += int((~finite).sum())
            reasons['outside_depth'] += int((finite & ~in_depth).sum())
            local = np.flatnonzero(in_depth)
            if not len(local):
                continue
            triangle_ids = hits['primitive_ids'].numpy()[local].astype(int)
            triangle_normals = hits['primitive_normals'].numpy()[local].astype(float)
            facing = triangle_normals@outward
            if settings['allow_backfaces']:
                triangle_normals[facing < 0] *= -1
                facing = np.abs(facing)
            acceptable = facing >= np.cos(settings['max_incidence_angle'])
            reasons['backface_or_grazing'] += int((~acceptable).sum())
            local, triangle_ids = local[acceptable], triangle_ids[acceptable]
            triangle_normals = triangle_normals[acceptable]
            if settings['normal_method'] == 'interpolated':
                uv = hits['primitive_uvs'].numpy()[local]
                weights = np.c_[1-uv.sum(axis=1), uv]
                normal = np.einsum('ij,ijk->ik', weights, self.normals[self.triangles[triangle_ids]])
                normal[np.einsum('ij,ij->i', normal, triangle_normals) < 0] *= -1
            else:
                normal = triangle_normals
            lengths = np.linalg.norm(normal, axis=1)
            usable = np.isfinite(normal).all(axis=1) & (lengths > 1e-8)
            reasons['invalid_normal'] += int((~usable).sum())
            indices = start+local[usable]
            points[indices] = origins[local[usable]]-distance[local[usable], None]*outward
            normals[indices] = normal[usable]/lengths[usable, None]
            components[indices] = self.components[triangle_ids[usable]]
            valid[indices] = True
        return points, normals, valid, components, reasons


def split_hits(points, normals, valid, components, settings, offset_points, normal_directions=None):
    """Never join invalid samples, different components or excessive pose/normal jumps."""
    segments, current = [], []
    splits = {'invalid': 0, 'component': 0, 'jump': 0, 'normal_angle': 0}
    threshold = np.cos(settings['max_normal_angle'])
    def finish():
        if len(current) >= settings['min_segment_points']:
            segments.append(np.asarray(current, dtype=int))
        current.clear()
    for index in range(len(points)):
        if not valid[index]:
            if current:
                splits['invalid'] += 1
            finish()
            continue
        if current:
            previous = current[-1]
            reason = None
            if components[index] != components[previous]:
                reason = 'component'
            elif (np.linalg.norm(points[index]-points[previous]) > settings['max_jump'] or
                  np.linalg.norm(offset_points[index]-offset_points[previous]) > settings['max_jump']):
                reason = 'jump'
            elif (np.dot(normals[index], normals[previous]) < threshold or
                  (normal_directions is not None and
                   np.dot(normal_directions[index], normal_directions[previous]) < threshold)):
                reason = 'normal_angle'
            if reason:
                splits[reason] += 1
                finish()
        current.append(index)
    finish()
    return segments, splits

# Morphological shrink-wrap reconstruction

Plugin: `preentend_perception/MorphologicalShrinkWrap`.

This is an independent, experimental implementation of the **simple wrap**
pipeline in V. K. Suriyababu, C. Vuik and M. Möller, *Towards a High Quality
Shrink Wrap Mesh Generation Algorithm Using Mathematical Morphology*,
Computer-Aided Design 164 (2023), 103608,
[DOI: 10.1016/j.cad.2023.103608](https://doi.org/10.1016/j.cad.2023.103608).
It follows Sections 3.1 and 6.1 for point-cloud reconstruction. It is not the
authors' implementation or a reproduction of their published benchmarks.
The smooth-wrap/RVD variant, developable filtering, explicit hole blocklists,
double wrapping and fluid-volume extraction are not implemented.

## Use

After rebuilding and sourcing the workspace, select the supplied configuration:

```bash
ros2 launch preentend_perception reconstruct_surface_service.launch.py \
  reconstruction_config:=$(ros2 pkg prefix --share preentend_perception)/config/reconstruct_surface_morphological_shrink_wrap.yaml
```

For bringup, pass the same `reconstruction_config` argument to
`preentend_bringup preentend.launch.py`. Run only one reconstruction server at
a time on the same endpoint. The bundled config uses `/home/ros2_ws/jobs`;
set `jobs_folder` to match capture and fusion. All plugin parameters are startup
parameters; restart the reconstruction node after editing them.

```bash
ros2 service call /reconstruct_surface preentend_perception/srv/ReconstructSurface \
  "{job_id: job_1, scan_id: scan_1}"
```

The existing service reads `fused.pcd` and atomically writes `mesh.ply` in
`<jobs_folder>/<job_id>/<scan_id>/`. Its interface and failure behavior are
unchanged. No additional service or intermediate file is required. The closed
output can subsequently be passed to `/mesh_to_sdf`.

## Paper steps and implementation

1. **Point cloud to oriented local triangles.** Deduplicate finite points and
   reject inputs without three-dimensional extent. CGAL's
   [advancing-front reconstruction](https://doc.cgal.org/5.6/Manual/tuto_reconstruction.html)
   supplies greedy, consistently oriented triangulated patches without input
   normals. Separate patches are oriented using their signed volume relative
   to the cloud bounding-box centre. This is a practical substitution for the
   paper's local triangulations and greedy orientation. Open patch orientation
   is heuristic and can fail for incomplete or strongly concave scans.
2. **Volumetric inside/outside classification.** Evaluate normalized signed
   triangle solid angles on voxel centres. Mark cells with absolute winding
   number at least `winding_threshold` as interior. The default 0.5 means half
   the solid angle of a closed surface; the paper's stated solid-angle threshold
   is not copied literally. A bounding-volume hierarchy uses an area-dipole
   approximation in the far field and exact triangle solid angles nearby.
   Values within 0.1 of the threshold are reevaluated exactly. This acceleration
   is a first-order approximation, not the paper's referenced fast-winding
   library or a certified error bound. Set `winding_opening_angle: 0.0` for
   exact summation everywhere. Observed point cells are also protected so that
   incomplete patches are not erased by uncertain classification.
3. **Dilation.** Use OpenVDB
   [active-topology morphology](https://www.openvdb.org/documentation/doxygen/Morphology_8h.html)
   for `topological_sphere_level` layers with 26-neighbour connectivity. This
   corresponds to a cubic voxel structuring element. Fill enclosed cavities
   using `extractEnclosedRegion` so internal components do not produce inner
   shells. Check the extracted surface. If it is disconnected, invalid, or
   retains handles with `require_genus_zero: true`, reject the request with a
   suggestion to increase the sphere level or voxel size. There is no silent
   fallback to Alpha Wrapping or a convex hull.
4. **Constrained erosion.** Erode with the same structuring element, one layer
   at a time, for at most the dilation count. Union the original interior and
   observed-cell mask back after each step; erosion cannot pass through those
   protected cells. Check every candidate surface with CGAL. Stop before a
   layer creates invalid geometry, extra components or disallowed handles.
   This whole-layer stopping rule is an added safeguard; it is more conservative
   than the paper's boundary-constrained erosion and can leave a larger offset.
5. **Surface extraction.** Use OpenVDB
   [topologyToLevelSet](https://www.openvdb.org/documentation/doxygen/TopologyToLevelSet_8h.html)
   with its implicit closing/dilation/smoothing disabled, followed by
   `volumeToMesh`. Split each dual-grid quad along its shorter diagonal.
   This uses an OpenVDB sparse tree at one uniform voxel resolution rather
   than the paper's custom 2:1-adaptive octree and integer distance levels.
   Distance-field reinitialization and meshing are checked for topology changes.
6. **Projection and smoothing.** CGAL nearest-neighbour searches project
   vertices towards the original point cloud. Alternate relaxed projection
   with Jacobi one-ring Laplacian averaging, following Algorithm 5. Bound each
   displacement and backtrack if a face flips, collapses, or creates a
   self-intersection. If no valid step can be found, retain the previous valid
   surface and report the stop in the log. This is deliberately more cautious
   than snapping all vertices directly to samples.
7. **Optional remeshing.** CGAL isotropic remeshing improves triangle sizes
   when enabled. Validate the final mesh again. A successful result is a single
   outward-oriented, closed triangle mesh with no detected degeneracies or
   self-intersections. With genus checking enabled its Euler characteristic
   `V - E + F` is 2. This validates the result, rather than assuming ordinary
   morphological closing always produces a topological sphere.

The point cloud is rebased to its bounding-box centre before float-based
OpenVDB meshing and translated back afterwards. This preserves local detail
for double-precision inputs located far from the origin. The fused-cloud
frame comment is preserved by the existing reconstruction service.

## Parameters

All names below have the `algorithm.` prefix. Lengths are metres unless noted.

| Parameter | Default | Meaning |
| --- | --- | --- |
| `voxel_size` | `0.0` | Voxel side length; zero chooses longest cloud extent / `grid_resolution` |
| `grid_resolution` | `96` | Approximate cells along the longest cloud axis when voxel size is automatic; 8–1024 |
| `topological_sphere_level` | `15` | Dilation layers, followed by up to this many erosion layers; 0–1024 |
| `winding_threshold` | `0.5` | Absolute normalized solid-angle threshold, strictly between 0 and 1 |
| `winding_opening_angle` | `0.25` | Far-field node radius / query-distance bound; 0 disables approximation, maximum 0.5 |
| `require_genus_zero` | `true` | Require a single topological sphere; false allows handles, still requiring a single valid closed surface |
| `projection_iterations` | `5` | Projection/smoothing cycles, 0 disables fitting |
| `projection_relaxation` | `0.5` | Fraction of nearest-sample displacement, `(0, 1]` |
| `smoothing_relaxation` | `0.2` | One-ring averaging weight, `[0, 1]` |
| `projection_step_limit` | `1.0` | Maximum vertex displacement per cycle, in voxels |
| `remeshing_iterations` | `0` | Optional CGAL isotropic-remeshing passes; 0–10 |
| `target_edge_length` | `0.0` | Remeshing edge length; zero chooses twice voxel size |
| `max_grid_voxels` | `16777216` | Conservative bound on the expanded voxel domain, checked before triangulation/allocation |
| `max_vertices` | `250000` | Extracted/final mesh vertex limit, also used to estimate remeshing cost |

## Tuning and limitations

Start with voxel size comparable to the desired detail scale, then increase
the sphere level until important gaps/handles close. The approximate maximum
offset is `sphere_level * voxel_size` along each coordinate axis. A fixed
sphere level is intentionally not an automatic genus solver: an insufficient
value returns an error. Finer grids require more dilation layers to bridge the
same physical gap. The budget counts the expanded bounding domain, not only
active OpenVDB voxels, because inside/outside classification visits that domain's
original bounding-box portion. Increase it only with adequate memory and time.

Hole closing and silhouette simplification intentionally sacrifice handles,
internal structures and some sharp detail. Setting `require_genus_zero: false`
allows handles; it does not promise to preserve the input genus. Large missing
regions have no unique reconstruction, and local orientation/winding heuristics
can give the wrong interior on incomplete scans, severe noise, intersecting
sheets, or inconsistent disconnected patches. A finite, valid output does not
guarantee that its shape is accurate or that it encloses every original sample.
Projection can shrink caps, round edges and leave an offset when guards stop
erosion or fitting. The algorithm is intended for a single object's exterior;
widely separated objects must be joined by dilation or the request fails.

This method is more expensive than one morphological closing call: it includes
Delaunay triangulation, winding evaluation and repeated meshing/intersection
checks. Fine voxels or small remeshing edges can be costly. The budgets bound
domain/mesh sizes but are not strict wall-time or total-memory limits.
Failures leave the previously saved mesh intact.

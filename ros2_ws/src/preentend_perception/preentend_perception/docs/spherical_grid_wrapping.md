# External spherical-grid wrapping

Plugin: `preentend_perception/SphericalGridWrapping`.

This experimental plugin implements the contracting-sphere reconstruction in
Sections 3.3.1–3.3.4 of S. Nieto Bastida and C.-Y. Lin, *Autonomous Trajectory
Planning for Spray Painting on Complex Surfaces Based on a Point Cloud Model*,
Sensors 23(24), 9634 (2023),
[DOI: 10.3390/s23249634](https://doi.org/10.3390/s23249634).
It implements only external extraction. There is no growing inner sphere or
second internal mesh. Painting trajectories, paint simulation and robot motion
are outside this reconstruction plugin's scope.

## Use

Rebuild and source the workspace, then select the supplied configuration:

```bash
ros2 launch preentend_perception reconstruct_surface_service.launch.py \
  reconstruction_config:=$(ros2 pkg prefix --share preentend_perception)/config/reconstruct_surface_spherical_grid_wrapping.yaml
```

The same `reconstruction_config` argument works with
`preentend_bringup preentend.launch.py`. Set `jobs_folder` in the YAML to match
capture and fusion. The existing endpoint and file convention apply:

```bash
ros2 service call /reconstruct_surface preentend_perception/srv/ReconstructSurface \
  "{job_id: job_1, scan_id: scan_1}"
```

Input is `<jobs_folder>/<job_id>/<scan_id>/fused.pcd`; output is `mesh.ply` in
the same folder. Failures preserve the previous mesh. All plugin parameters
are startup settings, so restart the reconstruction node after editing them.

## Method and implementation choices

1. Deduplicate finite points and calculate their centroid and PCA. Points must
   be noncollinear; a planar surface is supported with suitable sphere placement.
   Calculations use normalized local double coordinates to retain detail in
   small clouds located far from the frame origin.
2. Create the paper's organized latitude/longitude grid. Angular steps divide
   180 and 360 degrees with rounding up, so actual spacing never exceeds the
   requested value. The longitude seam is periodic, and each pole is a single
   vertex with a triangle fan. Away from the poles, the stopping rule uses four
   grid neighbours, rather than all six neighbours of its triangulation. A
   pole uses its full adjacent ring. PCA supplies a right-handed orientation;
   its polar axis is selected by `pca_axis`.
3. By default, centre the sphere at the point centroid. A signed `center_offset`
   moves it along the selected PCA axis, as suggested in the paper. Each axis
   sign is fixed so its largest-magnitude coordinate is positive. Eigenvalues
   are ordered from smallest to largest variance. Nearly repeated eigenvalues
   make the corresponding directions ambiguous. For direct control, specify
   `sphere_center` as XYZ in the cloud frame instead of an offset. An automatic
   radius encloses the input with a search margin; a supplied radius must
   enclose every input point from the chosen centre.
4. Contract active grid vertices towards the centre. Use CGAL's
   [KD-tree range searches](https://doc.cgal.org/5.6/Spatial_searching/index.html)
   to detect the first sample encountered within `search_radius`. The paper
   tests discrete positions. This implementation searches each swept segment
   and intersects it with the samples' search-radius balls, preventing the
   contraction step from skipping a nearby sample. Among contacts in a step,
   the outermost ball-entry position wins. The selected sample is projected
   onto the grid ray and its vertex stops. This radial projection differs from
   snapping to an arbitrary XYZ sample: it retains angular connectivity and
   avoids coincident vertices/folded triangles when several vertices select
   the same sample. Its transverse error is bounded by the search radius;
   it does not interpolate every input point.
5. Once one of its adjacent vertices has a direct cloud contact, an unhit
   vertex stops after `neighbor_stop_steps` iterations. Direct contacts take
   priority within each step. Only direct contacts trigger the rule; stops
   caused by the rule do not propagate indefinitely across unseen regions.
   This is a concrete interpretation of the paper's adjacent-contact rule,
   whose timing details are not fully specified. All contacts for one radius
   are evaluated before neighbor stops, making results independent of vertex
   traversal order. Retain neighbor-stopped vertices as bridges across small
   openings (the yellow points in the paper's Figure 7). Vertices that reach
   the centre without a contact or neighbour stop are discarded.
6. Keep triangles whose three vertices were retained. No triangles are created
   through missed rays at the sphere centre, and there is no automatic hole
   filling. CGAL repairs combinatorial patch junctions, removes isolated
   vertices, and checks triangle validity, degeneracy and self-intersection.
   `keep_largest_component` optionally extracts the largest external component
   by face count. Closedness is checked only when requested. Face winding is
   inherited from the sphere and points away from its centre. Existing mesh
   output stores geometry; the paper's normals can be derived from this mesh
   but are not added as PLY attributes by the reconstruction service.

CGAL provides searches, mesh handling and validation; Eigen provides PCA.
OpenVDB is not required for this algorithm because it operates directly on a
spherical grid, rather than a voxel volume. It is an independent implementation,
not the authors' code or a reproduction of their published benchmarks.

## Parameters

All names below have the `algorithm.` prefix. Lengths are metres in the fused
cloud frame. Zero-valued automatic length settings are resolved per request.

| Parameter | Default | Meaning |
| --- | --- | --- |
| `angular_resolution_deg` | `5.0` | Maximum latitude/longitude spacing, in `(0, 90]` degrees |
| `sphere_center` | empty | Optional explicit XYZ centre; leave the YAML line commented for automatic placement |
| `center_offset` | `0.0` | Signed displacement from the centroid along the selected PCA axis; cannot be combined with an explicit centre |
| `pca_axis` | `0` | Polar/offset axis: 0 smallest, 1 middle, 2 largest variance |
| `sphere_radius` | `0.0` | Initial radius; zero uses farthest point distance + twice search radius + contraction step |
| `search_radius` | `0.0` | Sample contact radius; zero uses 1.5 times median nearest-neighbour spacing, estimated from up to 2048 deterministically selected points |
| `contraction_step` | `0.0` | Radius reduction per step; zero uses half the contact radius |
| `neighbor_stop_steps` | `2` | Iteration delay after an adjacent direct contact; 0 stops in the same step, larger values allow deeper descent |
| `require_closed` | `false` | Reject open meshes when true; the paper normally extracts patches |
| `keep_largest_component` | `false` | Keep only the component with the most faces; false retains all valid external patches |
| `max_iterations` | `10000` | Maximum steps needed to contract the initial radius to zero |
| `max_queries` | `20000000` | Conservative bound: grid vertices times required contraction steps |
| `max_vertices` | `250000` | Initial grid and repaired output vertex limit |

The required iteration/query budgets are checked before contraction. They are
size/work limits, not strict wall-time or total-memory bounds. Explicit centres
or radii more than roughly 100 million cloud extents away are rejected for
numerical stability. A positive contraction step larger than the sphere radius
is clamped to that radius.

## Tuning and external-only limitations

For a complete object, start with the centroid and automatic lengths. Reduce
angular spacing to resolve smaller features. Search radius should be comparable
to sample spacing: too small leaves misses; too large rounds detail or joins
nearby surfaces. For a planar or selected exterior patch, place the sphere
centre on the opposite side of the part from the surface of interest. For
example, a plate at Z=1 viewed from +Z can use `sphere_center: [0.0, 0.0, -3.0]`.
The sphere still contracts from outside towards that centre. A centre on the
plate itself gives poor radial coverage.

Use a small neighbor-stop delay to bridge openings before descending to inner
geometry. Larger steps and delays reduce the rule's depth discrimination.
The rule is a heuristic, not a visibility or semantic classifier: large holes
whose rays have no adjacent outer contact can still expose internal samples.
Noise and outliers can become premature first contacts. The fused point cloud
should already be filtered. No separate internal reconstruction is run.

A single ray records at most one depth. Deep undercuts, handles and multiple
surface layers in one direction cannot be fully represented by one wrapping
sphere. Moving its centre changes which exterior is approximated. Unseen
regions are discarded, so partial scans can yield open boundaries or separate
patches. This method intentionally does not promise a watertight solid or a
complete enclosing mesh. Set `require_closed: true` to fail explicitly when
the output cannot be passed to `/mesh_to_sdf`, which requires a closed mesh.

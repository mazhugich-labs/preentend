# Cooperative evolutions reconstruction

`preentend_perception/CooperativeEvolutions` implements the two-front evolution
and central-surface fitting method from Wuyue Lu and Ligang Liu,
[Surface reconstruction via cooperative evolutions](https://doi.org/10.1016/j.cagd.2020.101831),
Computer Aided Geometric Design 77 (2020), 101831, Sections 4–5 and Algorithm 1.
It is an independent, experimental implementation, not the authors' source code
or a claim to reproduce their published benchmarks.

Select it using the provided configuration:

```bash
ros2 launch preentend_perception reconstruct_surface_service.launch.py \
  reconstruction_config:=$(ros2 pkg prefix --share preentend_perception)/config/reconstruct_surface_cooperative_evolutions.yaml
# Or pass the same reconstruction_config argument to preentend_bringup.
ros2 service call /reconstruct_surface preentend_perception/srv/ReconstructSurface \
  "{job_id: job_1, scan_id: scan_1}"
```

The service still reads `job_1/scan_1/fused.pcd` and atomically writes
`job_1/scan_1/mesh.ply` under `jobs_folder`. The default bringup configuration
continues to select Alpha Wrapping. Change `algorithm_plugin` or select this
configuration and restart reconstruction to switch algorithms.

## Method and numerical choices

1. Deduplicate finite samples and normalize coordinates by the cloud's bounding
   box diagonal. Estimate unoriented normals with CGAL quadratic jet fitting.
   No input normals or orientation propagation are used.
2. Evaluate Eq. (2): a normalized inverse-square weighted sum over the nearest
   `field_neighbors` samples, with each distance equal to
   `max(normal_distance_weight * Euclidean_distance, abs(normal.dot(delta)))`.
   The limit at an input sample is zero. Queries use a KD-tree on demand rather
   than the paper's interpolated adaptive octree field.
3. Initialize an outward-oriented small sphere inside the object and an
   enclosing sphere outside it. Both are explicit triangle meshes. For the
   current front, blend the sample and opposite-front distances as
   `min(opposite_distance / repulsion_factor, point_distance / distance_factor)`
   (Eq. 3). The opposite-front distance uses exact closest triangles via an
   AABB tree, replacing the paper's normal-plane front-distance approximation.
4. Alternate inner expansion and outer contraction. The desired displacement
   is `max(mixed_distance - epsilon, 0) * normal` (Eqs. 5–6), with the outer
   normal reversed. Solve stacked weighted least squares for force, cotangent
   Laplacian smoothness, and preservation residuals (Eqs. 4, 7–8). We use
   row-normalized cotangent coefficients and squared residual weights; the
   sparse normal equations are solved with Eigen LDLT. We interpret the paper's
   energy combination as separate least-squares residual blocks, avoiding
   cancellation between unrelated vector residuals.
5. Bound displacement, backtrack crossing steps, and verify that the two fronts
   remain disjoint and nested. Apply CGAL isotropic remeshing after deformation,
   with edge length decreasing with epsilon. Keep a minimum sphere resolution
   while the initial inner front is small. Check self-intersections and use
   CGAL's local smoothing/patch repair with genus preservation disabled when
   necessary. This replaces the paper's custom opposite-boundary stitching;
   topology changes are permitted but complex self-merging is not guaranteed.
6. Decrease epsilon to `epsilon_min`. Convergence accepts either small force or
   a stable least-squares equilibrium. At the final epsilon, require convergence
   of both fronts, a mean front gap no larger than
   `3 * repulsion_factor * epsilon`, and non-crossing outer-to-inner closest
   segments. When those conditions fail, reduce distance factor and smoothness
   by 0.8 and continue, following the feedback described in Section 5.
7. Map each outer vertex to its closest point on the inner front. Bind the
   nearest `target_neighbors` input samples by distance to that segment. Solve
   Eq. (9) exactly by clamping the mean scalar projection to the segment. Fit
   the outer topology to these targets with Laplacian smoothness (Eq. 10).
   Backtrack this fit if it folds the mesh. Validate a nonempty closed triangle
   mesh without degenerate faces or self-intersections before returning it.

## Initialization and limits

The paper assumes samples of an underlying **closed 3D surface**, with a seed
known to be inside it. The plugin requires at least six distinct points and
rejects planar/collinear clouds. It does not reconstruct open sheets.

The automatic seed is the bounding-box centre; its radius is the smaller of
5% of the diagonal and one quarter of the distance to the nearest sample.
This is a heuristic, not an inside/outside classifier. For a concave object or
torus, specify `algorithm.seed_center: [x, y, z]` at a known interior location
in the fused cloud frame. `seed_radius` must fit wholly inside that region.
The plugin checks sample clearance and enclosing-front containment, but cannot
prove a seed lies inside an unknown surface from incomplete unoriented data.
Multiple disconnected objects, thin parts and complex topology changes may
not converge; no alternate reconstruction algorithm is silently substituted.

Iteration and vertex budgets bound the requested work. A failure to converge,
repair geometry, or remain within budget returns `status: false` through the
service and preserves any existing `mesh.ply`. This method can be substantially
slower than Alpha Wrapping because it repeatedly deforms and remeshes two
surfaces. Quality depends on sampling density, seed placement and parameters.

## Parameters

All parameters are under `algorithm`, read at startup. Lengths use metres in
the input cloud frame, regardless of the internal normalization. An automatic
length is selected only when its configured value is exactly zero.

| Parameter | Default | Meaning |
| --- | --- | --- |
| `normal_neighbors` | 24 | Jet-fitting neighborhood, at least 6; bounded by input size |
| `field_neighbors` | 3 | M in the point field |
| `target_neighbors` | 12 | Nearby samples bound to each central-fit segment |
| `normal_distance_weight` | 0.7 | Normal-distance lower bound, in (0, 1] |
| `repulsion_factor` | 2.0 | Alpha in Eq. (3), at least 1 |
| `distance_factor` | 1.0 | Initial beta in Eq. (3), positive |
| `epsilon_initial` | 0 | Auto: max(15% diagonal, twice final epsilon) |
| `epsilon_min` | 0 | Auto: half median nearest-neighbor spacing |
| `epsilon_decay` | 0.5 | Multiplier per outer iteration, in (0, 1) |
| `min_edge_length` | 0 | Auto: median nearest-neighbor spacing |
| `edge_length_factor` | 2.0 | Target edge length / epsilon, subject to minimum edge and sphere resolution |
| `seed_center` | empty | Auto: bounding-box centre; otherwise three coordinates |
| `seed_radius` | 0 | Auto: min(5% diagonal, quarter of sample clearance) |
| `outer_radius_scale` | 1.25 | Initial outer sphere radius / half diagonal, greater than 1 |
| `force_weight` | 0.2 | Force least-squares weight, positive |
| `preserve_weight` | 0.8 | Preservation weight, nonnegative |
| `inner_smoothness_weight` | 0.1 | Expanding-front Laplacian weight, nonnegative |
| `outer_smoothness_weight` | 0.2 | Shrinking-front Laplacian weight, nonnegative |
| `target_weight` | 1.0 | Central-fit target weight, positive |
| `final_smoothness_weight` | 0.05 | Central-fit Laplacian weight, nonnegative |
| `convergence_tolerance` | 0.02 | Relative force/stationarity tolerance, in (0, 1) |
| `max_outer_iterations` | 16 | Epsilon stages plus final feedback iterations |
| `max_inner_iterations` | 200 | Deformations per front per stage |
| `remeshing_iterations` | 1 | Isotropic remeshing passes per deformation |
| `max_vertices` | 100000 | Per-front vertex budget, at least 66 |

Density estimation uses the median nearest-neighbor distance of a deterministic
subset of at most about 4096 samples. Point field and central fitting use the
full deduplicated input. Smaller epsilon and edge lengths increase detail and
computation; larger smoothness weights can remove detail. Increase the
iteration budgets if a valid seed and suitable resolution still fail to
converge. Stage logs report epsilon, mean front gap and mesh sizes in metres.

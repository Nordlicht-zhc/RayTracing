## 3. Methodology — KD-tree spatial acceleration

The KD-tree partitions a three-dimensional scene recursively using axis-aligned planes. Unlike a BVH, which partitions the set of primitives into bounding groups, a spatial KD-tree partitions the space itself. A primitive may therefore be referenced in both children whenever its bounding box intersects the splitting plane. The implementation uses a flat array of tree nodes and a separate array of leaf primitive IDs, retaining the shared scene without copying the underlying geometry.

To select a partition, seven interior candidate planes are sampled along each coordinate axis. We estimate the cost by the surface-area heuristic C = 1 + (A_L/A_P)N_L + (A_R/A_P)N_R, where A_P is the parent cell surface area, A_L and A_R are child surface areas, and N_L and N_R are primitive-reference counts. The selected split must reduce estimated cost compared with direct testing. A maximum depth of 32, a target leaf size of four, and explicit duplication limits prevent excessive subdivision.

Ray traversal is iterative. A local stack stores the nodes and parameter intervals remaining to be visited. The near child is processed before the far child, updating the closest known intersection and pruning farther cells. The shared primitive-intersection function enforces the same distance and object-ID tie-breaking rule as brute force. The data structure remains read-only after construction, allowing independent ray queries from multiple rendering threads.

Let N denote the number of primitives and D the tree depth. With a fixed number of candidate planes and bounded references, construction takes O(ND) time; stored space is O(N). Individual ray queries take O(V + P), where V is the number of visited nodes and P is the number of primitive intersection tests, including duplicate references. The worst-case query remains O(N), rather than logarithmic, because a ray can intersect many cells or poorly separable primitives.

## 4. Implementation and results — correctness and performance

We evaluated the shared brute-force, BVH and KD-tree implementations on identical synthetic scenes and camera-like rays. The four scene distributions were uniform, clustered, grid and overlapping. Scene sizes were 100, 1,000 and 10,000 primitives. Each benchmark used 4,096 rays with fixed seeds; five trials were executed in rotating algorithm order. Reported construction and query times are medians, measured separately. We verified each hit against brute force outside the timing interval. A separate stress workload directed rays at the overlapping cluster.

The implementation passed 25,180 deterministic intersection checks, including randomized mixed geometry and concurrent queries by four worker threads. All benchmark hit records matched the brute-force results. This validates the accelerator independently of image rendering. Pixel-level equivalence should additionally be checked after renderer integration.

For 10,000 objects, the KD-tree processed 4,096 rays in 6.153 ms for the uniform scene, 2.670 ms for the clustered scene, and 4.283 ms for the grid scene. Corresponding brute-force query times were 251.783, 247.893 and 242.556 ms, giving speedups of 40.92, 92.84 and 56.63 times. In the grid scene the KD-tree was faster than the current BVH (5.170 ms). The results are given in the accompanying benchmark CSV and SVG figure.

## 5. Discussion — structure-dependent performance

Spatial subdivision is especially useful when primitives occupy separable regions. However, if objects overlap heavily, splitting cells can duplicate references and increase the cost of traversal. In the focused overlapping scene, all rays hit and the KD-tree's split selection correctly terminated at a single leaf; its median query time was 318.014 ms versus 263.508 ms for brute force and 65.620 ms for BVH. In contrast, the wide overlapping workload had only five hits among 4,096 rays, giving a misleadingly large speedup if the hit rate is ignored. The two workloads must therefore be reported separately.

No spatial accelerator is uniformly superior for every scene. The KD-tree and BVH trade different split, box-test and primitive-test costs. The benchmark measures intersection-query throughput, not end-to-end rendering FPS, and the results should not be generalized to other implementations or hardware without further experiments.

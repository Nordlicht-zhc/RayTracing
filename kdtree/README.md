# Member C — KD-Tree accelerator and evaluation

Base repository: `Nordlicht-zhc/RayTracing`, commit `64a8ec7`.
This contribution adds files only; it does not modify the common accelerator, BVH, scene generator, or renderer.

## Integration

1. Copy the `kdtree/` directory into the repository root.
2. Include `#include "kdtree/KDTree.h"` and construct `rt::KDTree` alongside the other accelerators.
3. Add `kdtree/KDTree.cpp` to the application's source list.

```cpp
rt::KDTree kd;
kd.build(scene); // std::shared_ptr<const rt::Scene>
rt::Statistics stats;
auto hit = kd.intersect(ray, rt::Interval{}, stats);
```

Build once before rendering. Each worker must use its own Statistics object, then combine counters after joining. The tree does not hold mutable query state. It must not be rebuilt concurrently with queries. Object IDs are original indices in rt::Scene; the shared testObject function preserves exact-distance ties using the smallest ID. The root AABB is clipped once per query; internal nodes use split-plane tests instead of child box tests.

The renderer can add the header, instance or factory case, and compiled source. RenderScene materials, lights, camera, OBJ loading and the pixel-difference UI are outside this module. The accelerator accepts both spheres and triangles.

## Algorithm

This is a genuine spatial KD-tree, not a median object hierarchy. Each internal node divides its current spatial cell by one axis-aligned plane. A primitive is referenced in both children if its bounding box crosses or touches the plane. Seven sampled interior planes on each of the three axes are evaluated using an approximate surface area heuristic (SAH):

C = 1 + (A_left/A_parent) N_left + (A_right/A_parent) N_right.

The best candidate must cost less than direct primitive testing. Stop at four references, depth 32, an invalid cell surface area, excessive duplication (over 1.5 times the input count), or an exhausted leaf-reference budget. A global budget of eight references per input primitive is divided between children, bounding retained tree size. Splits with an empty child or two unchanged children are rejected.

During queries a local fixed-size LIFO stack holds node indices and ray parameter intervals. A split-plane test separates the near and far cell; the far cell is pushed first. After finding a hit, cells strictly farther than the best distance are skipped. Shared testObject evaluates the original ray interval and handles tie breaking even for duplicated primitives. Inclusive cell endpoints, conservative root bounds, and a one-ULP split tolerance avoid excluding boundary hits.

### Complexity

Let N be the input primitive count, B the number of sampled planes per axis (7), D the tree depth (at most 32), V the number of visited nodes, and P the number of primitive tests including repeated references.

- Build: O(B N D) under the fixed reference budget; boxes and per-level candidate scans dominate. This is an approximate SAH implementation, not the exact O(N log N) construction algorithm from the literature.
- Stored tree: O(N), with at most 8N leaf references. Temporary build storage has a conservative O(ND) bound.
- Query: O(V + P), with O(D) local stack space. Worst case O(N); no guaranteed logarithmic ray-query performance.
- Statistics: nodeVisits counts entered nodes; boxTests counts the root AABB test; splitTests counts internal plane tests; primitiveTests counts calls to testObject, including duplicate tests. Box and split tests are different operations and should not be compared as though they have equal cost.

## Verification and reproducibility

C++17, GCC 16.2.0 (w64devkit 2.12.1), Windows, Intel Core Ultra 9 275HX. Correctness test built with -O2; benchmark built with -O3 -DNDEBUG. No dependencies other than the existing repository and C++ standard library.

From the repository root, using PowerShell and a working GNU C++ compiler:

```powershell
.\benchmarks\RunBenchmarks.ps1 -Compiler g++
```

Or use an absolute compiler path, such as -Compiler 'C:\toolchain\bin\g++.exe'. The script writes a separate run directory. It compiles the test, executes it, builds the benchmark, executes both workloads, and regenerates the SVG chart.

The correctness test passed 25,180 checks: empty scenes and rebuild, tangency, rays parallel to a partition axis, bounded intervals, equal-distance ties, planar triangles, randomized scenes with spheres and triangles, and 4,000 queries across four concurrent worker threads. Hit existence, object ID, distance, and normal were compared exactly to BruteForce; the sequential tests also compare BVH. This is a finite deterministic test, not a formal proof and not a pixel-level rendering test.

## Measured results

See `benchmarks/results.csv`, `benchmarks/results_focused.csv` and `benchmarks/speedup.svg`.

All methods processed identical rays and identical scenes. Scene sizes were 100, 1,000 and 10,000 primitives, with four scene distributions and deterministic seeds. Each trial used 4,096 rays, repeated five times in rotating algorithm order; the table records median build and query time separately. The primary workload casts rays from a narrow camera-plane region towards uniformly sampled points in the scene. A focused workload aims at the overlapping cluster and is evaluated separately. The query benchmark does not include shading, image output, or renderer scheduling. Every query result was compared with the brute-force reference outside the timing interval; there were no mismatches.

| 10,000 primitives | Brute force (ms) | BVH (ms) | KD-Tree (ms) | KD speedup | KD primitive tests |
|---|---:|---:|---:|---:|---:|
| Uniform | 251.783 | 4.629 | 6.153 | 40.92x | 107,137 |
| Clustered | 247.893 | 0.677 | 2.670 | 92.84x | 123,444 |
| Grid | 242.556 | 5.170 | 4.283 | 56.63x | 102,995 |
| Overlap, wide | 235.373 | 0.346 | 0.588 | 400.16x | 50,000 |
| Overlap, focused | 263.508 | 65.620 | 318.014 | 0.83x | 40,960,000 |

Under the wide-overlap workload, only 5 of 4,096 rays hit the cluster; the large speedup mainly reflects root-level rejection. With focused rays, all 4,096 rays hit. KD-Tree rejects unhelpful splits and remains a single leaf, so its primitive-test count equals brute force and its overhead becomes visible. This is an important negative result, not an error or a reason to omit the experiment. In the grid case the KD-Tree was about 17% faster in elapsed query time than the current BVH, despite more primitive tests, because its split-plane traversal and box-test count differ. This observation is specific to these implementations and this measured workload; it does not establish universal superiority.

## References

- Bentley, J. L. (1975). Multidimensional binary search trees used for associative searching. Communications of the ACM, 18(9), 509–517. https://doi.org/10.1145/361002.361007
- Wald, I., & Havran, V. (2006). On building fast KD-trees for ray tracing, and on doing that in O(N log N). Proceedings of the IEEE Symposium on Interactive Ray Tracing, 61–69. https://dcgi.fel.cvut.cz/en/publications/2006/wald-rt-fkd/

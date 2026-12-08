# Octree C

[![CI](https://github.com/dm3bit/octree/actions/workflows/ci.yml/badge.svg)](https://github.com/OWNER/REPOSITORY/actions/workflows/ci.yml)

A native C17 port of the static 3D octree functionality of [Octree (OrthoTree)](https://github.com/attcs/Octree), originally developed by attcs.

Octree C is a lightweight spatial indexing library for efficiently finding potentially visible objects in large three-dimensional scenes. It indexes axis-aligned bounding boxes (AABBs) and accelerates frustum culling by rejecting or accepting entire spatial subtrees instead of testing every object individually. It is intended for game engines, real-time rendering and other applications with predominantly static geometry.

The port follows the original library's Morton-code-based spatial organization, but uses an independently optimized C implementation and a deliberately small public API. It is not a complete or API-compatible replacement for OrthoTree.

## Key features

- Native C17 implementation with a C++-compatible public header and no third-party production dependencies.
- Static 3D AABB indexing, including degenerate boxes representing points.
- Linear, breadth-first tree storage with compressed spatial paths and 64-bit Morton codes (maximum depth: 21).
- Compact structure-of-arrays node storage and contiguous entity ranges for entire subtrees.
- Adaptive partitioning with bounded optional scratch memory and an in-place fallback.
- Tight minimum bounding rectangles (MBRs) for subtree culling.
- Allocation-free frustum queries with plane-mask propagation, entire-subtree acceptance, prepared planes and batched AABB classification.
- Borrowed immutable geometry and caller-owned result buffers; returned entity IDs correspond to original input array indices.
- Transactional rebuilding: a failed build preserves the previous index.
- Concurrent read-only queries supported by the API contract, provided output buffers are separate and no mutation occurs.
- Persistent memory statistics, deterministic regression tests and reproducible benchmarks.

## Feature comparison

The upstream column describes OrthoTree v3.2.4. The C port intentionally focuses on static 3D frustum culling; unsupported features are not commitments for a future release.

| Feature | Original Octree / OrthoTree | Octree C |
| --- | --- | --- |
| Language | C++20 or later | C17; callable from C++ |
| Distribution | Header-only | Compiled static library |
| Dimensions | 2D, 3D and general N-dimensional trees (up to 63 dimensions) | 3D only |
| Maximum 3D depth | 21 | 21 |
| Morton-code spatial indexing | Yes | Yes |
| Static AABB octree | Yes | Yes |
| Point indexing | Dedicated point trees | Degenerate AABBs |
| Dynamic insertion, update and removal | Yes | No; full rebuild |
| Loose octree | Yes | No |
| Static BVH | Yes | No |
| Geometry ownership | Borrowed and managed variants | Borrowed immutable AABB array |
| Custom geometry/container adapters | Yes | Fixed public geometry types and contiguous arrays |
| Parallel execution policies | Yes, optional | No internal parallel execution |
| Frustum culling | Yes | Yes, allocation-free caller-owned output |
| Range and pick search | Yes | Not implemented |
| Nearest-neighbor search | Yes | Not implemented |
| Ray intersection queries | Yes | Not implemented |
| Standalone plane queries | Yes | Not implemented |
| Collision detection | Yes | Not implemented |
| Custom query predicates and traversal | Yes | Not exposed |
| Serialization | Yes | Not implemented |

## Performance comparison

The following results come from the completed construction and frustum-culling comparison recorded on **27 November 2026**, after the construction and query optimizations and before migration of the benchmarks to the opaque public C API. They are historical measurements of the underlying implementation, not a fresh measurement of the current public wrapper.

### Benchmark environment

- CPU: Intel Core Ultra 7 155H.
- OS: Ubuntu Linux, x86-64.
- Compilers: GCC / G++ 13.3.0.
- Builds: Release, with and without link-time optimization (LTO).
- Upstream: OrthoTree v3.2.4, commit `082c9304ea477a7f723e53b3d90f4106717d4ca8`.
- Upstream configuration: static 3D float AABB tree, MBR node geometry, looseness 1.0, out-of-space insertion disabled.
- Both implementations: maximum depth 8, target node occupancy 16, query tolerance zero.
- Workloads: six deterministic spatial distributions at 10,000, 100,000 and 1,000,000 entities; 7 orthographic and 64 perspective frustums per scene; 5 paired repetitions.

### Overall results

Speedup is upstream time divided by native C time; values above 1 indicate a faster C implementation.

| Metric | Without LTO | With LTO |
| --- | ---: | ---: |
| Median construction speedup (18 scenes) | 1.00× | 1.08× |
| Median frustum-query speedup (1,278 cases) | 5.98× | 6.70× |
| Aggregate frustum-query speedup | 6.23× | 6.71× |
| Aggregate perspective-query speedup | 4.80× | 5.05× |
| Aggregate orthographic-query speedup | 36.20× | 41.84× |

Median speedups are medians of per-case paired speedups. Aggregate speedups are ratios of summed per-camera median query times, not averages of speedup ratios.

### Construction — 1,000,000 entities

Release with LTO; median build time in milliseconds. Initial handle/object creation, final destruction and input generation are excluded.

| Distribution | Original Octree (ms) | Octree C (ms) | Paired speedup |
| --- | ---: | ---: | ---: |
| Points | 89.05 | 76.35 | 1.17× |
| Uniform | 94.97 | 86.52 | 1.10× |
| Clustered | 78.37 | 74.73 | 1.01× |
| Mixed | 124.31 | 103.88 | 1.13× |
| Large | 31.62 | 27.83 | 1.13× |
| Planar | 106.14 | 99.04 | 1.07× |

### Frustum culling — 1,000,000 entities

Release with LTO; mean of the 64 per-camera median perspective query times, in milliseconds.

| Distribution | Original Octree (ms) | Octree C (ms) | Aggregate speedup |
| --- | ---: | ---: | ---: |
| Points | 4.857 | 0.326 | 14.92× |
| Uniform | 7.961 | 0.974 | 8.17× |
| Clustered | 6.399 | 0.309 | 20.73× |
| Mixed | 14.676 | 2.142 | 6.85× |
| Large | 25.445 | 8.525 | 2.98× |
| Planar | 5.965 | 0.404 | 14.75× |

## Building

Requirements: CMake 3.20 or later and a C17 compiler. A C++20 compiler is needed only for the optional upstream comparison. Tests and benchmarks use development-only Git submodules.

```sh
git submodule update --init --recursive
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build --parallel
ctest --test-dir build --output-on-failure
```

To build just the library without test dependencies:

```sh
cmake -S . -B build/library -DCMAKE_BUILD_TYPE=Release \
    -DOCTREE_BUILD_TESTS=OFF \
    -DOCTREE_BUILD_BENCHMARKS=OFF
cmake --build build/library --parallel
```

### CMake integration

Add the library as a source dependency:

```cmake
add_subdirectory(external/octree)
target_link_libraries(your_target PRIVATE octree::octree)
```

Alternatively, install it and use `find_package`:

```sh
cmake --install build/library --prefix /your/install/path
```

```cmake
find_package(octree CONFIG REQUIRED)
target_link_libraries(your_target PRIVATE octree::octree)
```

Set `CMAKE_PREFIX_PATH` to the installation prefix when configuring the consuming project if needed.

## Quick start

```c
#include <octree/octree.h>
#include <stdio.h>
#include <stdlib.h>

int main(void)
{
    const ot_aabb_t boxes[] = {
        { .min = {{-1.0f, -1.0f, -1.0f}}, .max = {{1.0f, 1.0f, 1.0f}} },
        { .min = {{10.0f, 10.0f, 10.0f}}, .max = {{12.0f, 12.0f, 12.0f}} }
    };
    const size_t count = sizeof(boxes) / sizeof(boxes[0]);
    ot_octree_t* tree = ot_octree_create();
    if (!tree) {
        return EXIT_FAILURE;
    }

    /* Automatic world bounds and default configuration. */
    if (!ot_octree_build(tree, boxes, count, NULL, NULL)) {
        ot_octree_destroy(tree);
        return EXIT_FAILURE;
    }

    /* Orthographic frustum enclosing [-2, 2] on all three axes. */
    const ot_frustum_t frustum = { .planes = {
        [OT_FRUSTUM_LEFT]   = { {{ 1.0f,  0.0f,  0.0f}}, -2.0f },
        [OT_FRUSTUM_RIGHT]  = { {{-1.0f,  0.0f,  0.0f}}, -2.0f },
        [OT_FRUSTUM_BOTTOM] = { {{ 0.0f,  1.0f,  0.0f}}, -2.0f },
        [OT_FRUSTUM_TOP]    = { {{ 0.0f, -1.0f,  0.0f}}, -2.0f },
        [OT_FRUSTUM_NEAR]   = { {{ 0.0f,  0.0f,  1.0f}}, -2.0f },
        [OT_FRUSTUM_FAR]    = { {{ 0.0f,  0.0f, -1.0f}}, -2.0f }
    } };

    ot_entity_id_t visible[2];
    size_t visible_count = 0;
    if (!ot_octree_frustum_cull(tree, &frustum, 0.0f,
                               visible, count, &visible_count)) {
        ot_octree_destroy(tree);
        return EXIT_FAILURE;
    }

    printf("Visible entities: %zu\n", visible_count); /* 1 */
    ot_octree_destroy(tree);
    return EXIT_SUCCESS;
}
```

The public API is defined in [`include/octree/octree.h`](include/octree/octree.h). Input AABBs must remain alive, immutable and at the same address until clearing, destruction or successful rebuilding. Output capacity must be at least the number of indexed entities. Frustum planes use `dot(normal, point) = distance`, with normalized inward-facing normals. Culling is conservative: touching boxes are not rejected by the touching plane, and passing all plane tests does not guarantee exact geometric intersection.

## Tests and benchmarks

```sh
./scripts/run_tests.sh
./scripts/run_benchmarks.sh
./scripts/run_upstream_completed.sh
```

The upstream comparison is strict by default. To reproduce the historical run with explicitly logged near-boundary differences:

```sh
OCTREE_BENCH_ALLOW_BOUNDARY_DIFFS=1 ./scripts/run_upstream_completed.sh
```

The opt-in does not relax the native implementation's independent visibility checks. The retained benchmarks now exercise the public C API; rerun them for current performance numbers.

## License

Octree C is licensed under the MIT License.
See [LICENSE](LICENSE) for details.

This library is a native C17 port of selected functionality
from [Octree (OrthoTree)](https://github.com/attcs/Octree),
originally developed by Attila Csikós.

The original copyright and license notices are retained.
### Exact AABB queries

`ot_octree_query_aabb()` returns original geometry indices for all boxes
intersecting a finite, closed query AABB, including touching boundaries and
point boxes. The output capacity must cover the entire indexed entity count;
results are unordered and unique. As with frustum culling, queries allocate
nothing, preserve output on invalid input and require immutable borrowed
geometry. This query uses direct axis comparisons and does not change frustum
culling or tree construction.

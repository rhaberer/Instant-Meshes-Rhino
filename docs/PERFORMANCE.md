# Remeshing performance

## Grasshopper mesh validation

The worker owns a snapshot of the input. When a result is ready, the component checks the live mesh against that snapshot under a read-only Rhino mesh lock. A match lets the component reuse the vertex and triangle arrays. It reads options and guides again on each pass. Changed meshes, unavailable buffers and point clouds use the regular snapshot path.

These are median validation times for unchanged double-precision plane grids in Rhino 8 on macOS. The Release assembly ran five warm-up pairs and 15 measured pairs per grid, alternating order. Each measurement includes the final geometry equality check. Allocations cover the managed solution thread during validation.

| Input | Rebuild and compare | Direct comparison | Managed allocation, rebuild → direct |
| --- | ---: | ---: | ---: |
| 40,000 quads | 1.74 ms | 0.17 ms | 2.89 MB → 32 B |
| 250,000 quads | 10.88 ms | 0.82 ms | 18.01 MB → 32 B |
| 1,000,000 quads | 25.44 ms | 3.08 ms | 72.02 MB → 32 B |
| 2,000,000 triangles | 29.69 ms | 3.21 ms | 60.02 MB → 32 B |

Full four-worker solves at 500 and 1,200 target vertices reproduced the earlier output mesh checksums on both the 250,000-quad and 1,000,000-quad grids. The million-quad solves took about five seconds each. The main savings are in UI-thread work and temporary allocations during publication.

## Worker scaling

The current managed solver defaults to four workers. These are median wall times on a 10-logical-processor Apple Silicon Mac with .NET 10.0.9, using the Release build targeting .NET 8. Each case ran two warm-up pairs followed by four measured pairs, alternating which worker count ran first. Tiered compilation was disabled. Times cover the entire core solve, including preprocessing, fields, extraction, smoothing, and curve constraints where applicable. The batch also includes the Grasshopper batch scheduler. File parsing, Rhino geometry conversion, and Grasshopper publication are outside the timed interval. [Raw samples, fixture hashes and output hashes](../benchmarks/worker-scaling.json)

| Input | One worker | Four workers | Speedup |
| --- | ---: | ---: | ---: |
| Torus, 1,920 triangles | 67 ms | 69 ms | 0.97× |
| Dense torus, 69,120 triangles | 1.15 s | 715 ms | 1.61× |
| Same dense torus with both curve guides | 1.03 s | 547 ms | 1.89× |
| Stanford Armadillo, 345,944 triangles | 7.08 s | 4.46 s | 1.59× |
| Large torus, 377,280 triangles, ordinary arithmetic | 3.18 s | 2.25 s | 1.41× |
| Oriented torus, 10,368 points | 366 ms | 280 ms | 1.31× |
| Batch of eight small torus solves | 904 ms | 220 ms | 4.11× |

All rows use stable arithmetic except the large torus. The guided mesh has both orientation and edge-path constraints at strength 0.65. The batch uses eight uncached solves on the small torus with vertex targets from 200 to 270. One worker runs those solves sequentially. Four workers run up to four meshes concurrently.

Across 12 configurations, every timed and warm-up solve reproduced face arity, ordered indices, vertex coordinates, vertex normals, and face normals byte for byte. The same geometry hashes also matched the pre-threading C# solver with curve guides. The matrix includes creases, aligned boundaries, intrinsic triangle output and the Stanford Bunny. A separate check ran the compiled Grasshopper assembly’s batch code and verified iteration keys, mixed worker limits, per-item errors, cancellation, and recovery. Timings vary with machine load.

Run the comparisons from the repository root. The runner emits all eight timed samples and checks the output of each solve.

~~~sh
dotnet build tests/InstantMeshes.Parity -c Release
DOTNET_TieredCompilation=0 dotnet tests/InstantMeshes.Parity/bin/Release/net8.0/InstantMeshes.Parity.dll \
  --worker-benchmark tests/fixtures/generated/torus-dense.obj 2000 stable guides
DOTNET_TieredCompilation=0 dotnet tests/InstantMeshes.Parity/bin/Release/net8.0/InstantMeshes.Parity.dll \
  --worker-benchmark tests/fixtures/generated/torus.obj 200 stable batch
~~~

## Version 1.0.0

The release benchmark covers 17 configurations in both ordinary and stable arithmetic, including creases, disconnected sheets, oriented point clouds, the 345,944-triangle Stanford Armadillo, and a generated 377,280-triangle torus. The comparison uses one worker on Apple Silicon. Warm solver times exclude file I/O and process launch. Ordered indices and all coordinates matched the pinned C++ port in 33 of 34 comparisons. Stable Stanford Bunny reproduced the known topology difference. [Results and fixture attribution](../benchmarks/1.0.0.md) · [Raw samples](../benchmarks/1.0.0.json) · [Stable Bunny analysis](STATUS.md#stable-mode-stanford-bunny)

The managed core ran in Release on .NET 10.0.9. The arm64 Clang build of the pinned port used O2 with floating-point contraction, fast math, and Eigen vectorization disabled. Each implementation ran three warm-up solves and three timed solves per process across two alternating process pairs. The reported p95 is the slowest of the six samples. The JSON includes input hashes, options, output comparisons, allocations, and process peak memory. Live Rhino and Grasshopper workflow timing is pending.

### Reproduce the release benchmark

Use a clean checkout of the C++ port at the revision in [NOTICE.md](../NOTICE.md), with its vendor sources populated, and run the benchmark from the C# repository root. The benchmark generates the 377,280-triangle torus in a temporary directory. The optional provider and dense-patch arguments include the downloaded scans and the archived 68,310-triangle creased patch. [Provider preparation](../tests/fixtures/FIXTURES.txt) · [Historical snapshot containing the dense patch](https://github.com/rhaberer/Instant-Meshes-C-/blob/defc829e13d6694608c68e151fd82943c57d1cd0/InstantMeshesRhino-0.1.3.zip)

~~~sh
python3 tests/reference/benchmark_release.py \
  --port ../InstantMeshesPort \
  --providers /path/to/prepared/providers \
  --dense-patch /path/to/dense-creased-patch.obj \
  --release 1.0.0 \
  --output artifacts/performance/1.0.0.json
~~~

## Historical benchmarks

The earlier controlled benchmark used a private 377,280-triangle input. The 0.1.2 managed core and pinned C++ port matched ordered output on that input. C# took **1.783 s** versus **1.804 s** in ordinary mode and **2.302 s** versus **2.775 s** in stable mode. The 0.1.3 core had matching method definitions and IL. Its timing screen was too variable for a fresh speed claim. [Historical performance report and raw data](https://github.com/rhaberer/Instant-Meshes-C-/blob/defc829e13d6694608c68e151fd82943c57d1cd0/InstantMeshesRhino-0.1.3.zip) · [Qualification history](STATUS.md)

### Original Instant Meshes executable

A separate historical run built the upstream executable as arm64 Release with O3 and ran each sample in a fresh process with deterministic settings and one worker. The upstream executable has ordinary arithmetic. Compute time excludes OBJ I/O. Wall time measures the full command.

| Input | Original compute median | Original CLI wall median |
| --- | ---: | ---: |
| Grid, 1,152 triangles | 17 ms | 28.4 ms |
| Creased patch, 68,310 triangles | 290 ms | 358.0 ms |
| Private mesh, 377,280 triangles | 1.696 s | 1.950 s |

The original executable used different build settings and produced different ordered output from the earlier C# build on the private mesh. The release benchmark above uses the pinned port for controlled comparisons. [Historical original CLI captures](https://github.com/rhaberer/Instant-Meshes-C-/blob/defc829e13d6694608c68e151fd82943c57d1cd0/InstantMeshesRhino-0.1.3.zip)

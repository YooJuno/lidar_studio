# Performance measurements

The portable point loaders read bounded blocks instead of calling the stream
once per point or label. Conventional float32 XYZI binary PCD files are read
directly into the point buffer. Float64/XYZ NumPy, generic PCD fields, intensity
sidecars and point labels use block conversion. Point-label summaries use a
bounded histogram rather than a tree lookup for every point.

## Reproduce file loading

Build with tests enabled, then run:

```sh
cmake --build build --target lidar_studio_io_benchmark
build/lidar_studio_io_benchmark /path/to/cloud.pcd 100
```

On Windows, use `build/Release/lidar_studio_io_benchmark.exe`. The executable
uses the same loader and display normalization as Studio, with three warmups.
It reports p50 and p95 in milliseconds. Compare Release builds on the same host
and input, without simultaneous builds, inference or other heavy work.

Local measurements on macOS 26.6.2 / arm64, 498,672 points from four repetitions
of the pinned Patchwork++ `000000.bin` scan, warm filesystem cache, 100 measured
iterations:

| Input | Before p50 | After p50 | Before p95 | After p95 |
| --- | ---: | ---: | ---: | ---: |
| Packed binary PCD XYZI | 19.36 ms | 4.58 ms | 19.47 ms | 4.66 ms |
| Float64 NumPy XYZI | 16.46 ms | 11.86 ms | 16.56 ms | 12.50 ms |
| Float32 NumPy XYZ | 15.00 ms | 10.30 ms | 15.07 ms | 10.51 ms |

The implementation applies on all supported OSes. These timings describe this
host and warm-cache loading, not guaranteed speedups on other hardware or cold
network storage. File indexing, inference and rendering are separate costs.

## Inference and playback

**Objects → Inference performance → CPU threads** controls CPU execution on
every OS. `Auto` retains the bounded default and idle workers sleep between
requests. The explicit count is capped by the process's available CPUs.
Changing it restarts the detector after releasing the slider; it is saved in
the recording profile. CUDA uses its existing execution pool.

The detector benchmark supports all six installed models:

```sh
python tools/benchmark_detector.py --model tiny --provider cpu \
  --model-dir /path/to/centerpoint-tiny-v4.1 --cloud /path/to/cloud.bin \
  --cpu-threads 6 --iterations 50
```

Use `--cloud-format nuscenes` for five-float records, or `--cloud-format npy`.
Run with the installed detector interpreter so the same NumPy/ONNX Runtime
versions are used. Compare CPU counts and report p50/p95, preprocessing,
inference and postprocessing separately. Keep precision and inputs fixed. More
threads can hurt playback even when isolated inference improves.

For accuracy-preserving system comparisons, use the existing [perception
benchmark and report comparison](benchmark.md), then replay at sensor rate to
inspect UI response and dropped frames. Ground, tracking, GPU execution and disk
I/O must be measured on the target platform rather than inferred from CPU-only
results.

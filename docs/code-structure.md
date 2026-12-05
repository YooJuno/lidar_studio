# Code structure

## External algorithms

`third_party/` holds the FugSeg, GSeg3D and Patchwork++ submodules, the pinned LineFit source snapshot and dependency notices. `git submodule update --init --recursive` restores the recorded submodule revisions.

`cmake/third_party/` selects the ground-segmentation cores and pins the ImGui and odometry downloads by commit or release and archive hash. The FugSeg, GSeg3D, LOAM and Elevator-LIO patches live in `cmake/third_party/patches/`. CMake applies them to copies of the affected files in the build directory. Keep new third-party sources at their pinned upstream revision and implement format conversion, settings and result handling in Studio adapters. [Source and license notices](../THIRD_PARTY_NOTICES.md)

Object detection uses the published ONNX models listed with their hashes in `python/lidar_detection/models.py`. The CenterPoint installer writes a separate portable inference graph that connects the published encoder and head. The original ONNX files stay intact. TransFusion loads the published ONNX graph directly. TerraSeg runs from a verified upstream checkout with a verified checkpoint. [Source and license notices](../THIRD_PARTY_NOTICES.md)

## Studio code

| Area | Responsibility |
| --- | --- |
| `src/main.cpp` | Application entry point. |
| `src/viewer/` | Window, playback, camera and frame processing. `panels/` holds workspace controls. `render/` holds OpenGL programs and the panorama cache and palette. |
| `src/io/` | Live input routing, ROS bag readers in `bag/`, direct sensors and PCAP in `ethernet/`, point cloud files in `pointcloud/`. |
| `src/alignment/` and `src/roi/` | IMU alignment, box operations and point exports. |
| `src/algorithms/ground/builtin/` | Studio's Fast grid, Grid and RANSAC implementations. |
| `src/algorithms/ground/upstream/` | Studio adapters for FugSeg, GSeg3D, LineFit and Patchwork++. |
| `src/algorithms/odometry/` | Studio continuous-time ICP and shared scan metadata. `upstream/` contains the KISS-ICP, Kinematic-ICP and LOAM adapters. |
| `tools/rko_lio/` and `tools/elevator_lio/` | Studio replay executables for the upstream estimators. |
| `src/algorithms/` | Ground dispatch and clustering, with optional GPU backends in `cuda/` and Kalman tracking in `tracking/`. |
| `src/inference/` and `python/lidar_detection/` | Model subprocess transport and lifecycle. The `adapters/` directories contain detector input packing and output decoding. |
| `src/datasets/` and `src/training/` | Dataset review, bundled example manifests and training jobs. |
| `src/benchmark/` and `tools/benchmark_perception.py` | Ordered offline replay, evaluation and report generation. The native runner calls the same ground, detection and tracking code as Studio. |
| `src/settings/` and `src/platform/` | Configuration, settings and system file dialogs. |

Shared C++ interfaces are under `include/lidar_viewer/`. Private headers stay next to their implementation.

When updating a vendor version, review the relevant integration header and adapter against the new commit. Run the algorithm tests and compare predictions on fixed scans before accepting the update. The benchmark guide covers repeatable runs and result interpretation. [Benchmark guide](benchmark.md)

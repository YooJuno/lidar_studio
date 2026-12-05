# Elevator-LIO replay worker

LiDAR Studio can bundle a separate GPL-2.0-or-later executable for offline playback of the calibrated MID-360 recordings from Yifan Zhang and the Elevator-LIO authors.

Build LiDAR Studio with `-DLIDAR_STUDIO_ENABLE_LIO=ON`. The worker needs CMake 3.20+, a C++17 compiler, PCL common and filters, and yaml-cpp. CMake fetches the pinned yaml-cpp source if needed. OpenMP is optional. The executable and its `lio-config` directory ship together. A standalone worker build uses `cmake -S tools/elevator_lio -B build/lio` and `cmake --build build/lio --config Release`.

The worker uses IMU initialization and integration, scan deskewing, the iterated ESKF, the local ikd-tree map and the automatic elevator entry and exit logic from [Elevator-LIO at 4868796](https://github.com/xiaofan4122/Elevator-LIO/tree/48687967aaf20d5fa5f66195dd4e4e9b85849bc1). The wrapper replaces ROS transport with replay files. The build omits optional GUI plots, ROS map relocation and diagnostic PCD output. Two modes share the same estimator. Elevator-LIO enables the elevator state and LIO disables it.

For corresponding source, use this directory in the [LiDAR Studio repository](https://github.com/YooJuno/lidar_studio/tree/dev/tools/elevator_lio) and the [pinned upstream tree](https://github.com/xiaofan4122/Elevator-LIO/tree/48687967aaf20d5fa5f66195dd4e4e9b85849bc1). Upstream source retains its file-level notices. The bundled `LICENSE` contains the upstream license text.

The replay manifest starts with `lidar-studio-lio-v1`, a quoted absolute path to the raw IMU TSV and then one quoted absolute XYZI path per scan. Each matching `.livox` sidecar has a little-endian u64 base time in nanoseconds, followed by one u32 relative nanosecond offset, one u8 tag and one u8 line per XYZI point. The result contains the same protocol identifier and a row per estimated pose with zero-based scan index, xyz metres, xyzw quaternion, processing time in milliseconds, elevator flag and cabin displacement in metres. A final `lost INDEX` row marks where indoor motion exceeded 15 m/s plus 0.35 m of positional slack. The run keeps the poses preceding that point.

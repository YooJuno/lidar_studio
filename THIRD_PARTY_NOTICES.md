# Third-party code, models and example data

The root MIT license covers original LiDAR Studio code by Yoo Junho, except
files with their own license notices. It does not replace the terms of
third-party code, model weights, datasets or dataset-derived media.

## Integrated algorithms and detection code

| Component | License | Notices / source |
| --- | --- | --- |
| FugSeg | MIT | `third_party/fugseg/LICENSE` |
| GSeg3D | BSD-3-Clause | `third_party/ground_segmentation/LICENSE.txt` |
| LineFit | BSD-3-Clause | `third_party/linefit_ground_segmentation/LICENSE` |
| Patchwork++ | BSD-2-Clause | `third_party/patchwork_plusplus/LICENSE` |
| Autoware-derived CenterPoint adapters | Apache-2.0 | Existing SPDX headers and `third_party/licenses/Autoware-CenterPoint-*` |
| AWML ShortRange models and adapter notices | Apache-2.0 | `third_party/licenses/AWML-CenterPoint-*` |
| Autoware TransFusion LiDAR | Apache-2.0 | [Official model and preprocessing reference](https://huggingface.co/AutowareFoundation/lidar_transfusion) |
| TerraSeg Small | Apache-2.0 (source), CC BY-NC-SA 4.0 (weights) | [TU Delft source](https://github.com/tudelft-iv/TerraSeg), [official model and training-data terms](https://huggingface.co/TedLentsch/TerraSeg) |

Files marked `SPDX-License-Identifier: Apache-2.0`, including the detection
preprocessing/postprocessing adapters and native helper, retain that license.
The third-party algorithm adapters retain their upstream attribution.
The build-time compatibility changes for FugSeg, GSeg3D, LOAM and
Elevator-LIO are listed in [the patch directory](cmake/third_party/patches).

## Optional offline odometry

- [KISS-ICP](https://github.com/PRBonn/kiss-icp/tree/1ffa7d7512f10bfc8b1185095011fa31184019e3) and [RKO-LIO](https://github.com/PRBonn/rko_lio/tree/500d61627a72e6a40fd18574a6d45fe836afc623) retain their MIT notices in the package's `third-party-licenses` directory.
- [Kinematic-ICP](https://github.com/PRBonn/kinematic-icp/tree/d5b513e7a4822362e8307fbed5ff52f0b502a9eb) and [Dan McGann's LOAM library](https://github.com/DanMcGann/loam/tree/48fc3a8c05ec3ea19c57f9565f453292c36b9bdf) retain their MIT notices.
- Extended odometry uses Sophus, robin-map and spdlog under MIT, and oneTBB under Apache-2.0 with its upstream notices.

The Elevator-LIO worker by Yifan Zhang and the upstream contributors runs
as a separate GPL-2.0-or-later executable. Its corresponding source and
upstream revision are listed in [the worker documentation](tools/elevator_lio/README.md).
Packaged workers include the upstream license under `lio-config/LICENSE`.

## Core build and runtime dependencies

PCL (BSD-3-Clause), Dear ImGui (MIT), GLFW (Zlib), GLEW (its BSD/MIT/SGI
notices), nanoflann (BSD-2-Clause), Eigen (MPL-2.0 and accompanying notices),
Boost (BSL-1.0), curl (curl license), libarchive (BSD and accompanying
notices), HDF5 (BSD-style and accompanying notices), Blosc (BSD-3-Clause), SQLite (public domain),
zlib (Zlib) and OpenSSL (Apache-2.0) retain their
upstream licenses. Bundled runtimes and Python packages retain their own
notices, including Python, NumPy, ONNX and ONNX Runtime.

Distributed packages include license texts in `third-party-licenses` (macOS)
or the corresponding resource directory. Runtime package notices remain in
the runtime's `*.dist-info/licenses` directories. The app's About window
provides a read-only license browser.

## Original pretrained models

tiny and AWML ShortRange weights retain their original Apache-2.0 model-card
and legal notices. Weights are not committed to the source repository. Mac
release bundles include them; the app can also download verified originals
into user storage. Model cards and training-data terms still apply. The
project's MIT license grants no additional rights over third-party data.

Autoware Base, Sigma, ShortRange v4.1 and TransFusion LiDAR weights are installed
separately from checksum-pinned official releases and retain their Apache-2.0
model cards and training-data terms. The private CPython runtime downloads on
Windows x64, Linux x64 and macOS arm64 retain the Python Build Standalone notices.

TerraSeg Small weights are installed separately
from their pinned official releases. TerraSeg requires explicit acceptance of
its noncommercial model terms during setup.

## Examples and media

- KITTI-derived screenshots and demo recordings: CC BY-NC-SA 3.0, as described
  in `docs/images/README.md` and `docs/media/SOURCE.md`.
- UrbanV2X driving examples: CC BY-NC-SA 4.0, credited in `docs/examples.md`.
  The app downloads these separately; they are not licensed under MIT.
- Ouster SDK recordings: CC BY-NC-SA 2.0, downloaded from Ouster.
- MOVIN indoor motion: CC BY-NC 4.0 for non-commercial research and education.
  The app downloads the selected data from the authors' archive and converts
  it locally. See `docs/examples.md` for the authors and source.
- GrandTour recordings: CC BY-SA 4.0, credited to Jonas Frey et al. in
  `docs/examples.md`. The app converts the publisher's selected LiDAR stream
  to timestamped XYZI scans and downloads its ADIS IMU stream under the same license.
- Elevator-LIO recordings: CC BY 4.0, credited to Yifan Zhang et al. in
  `docs/examples.md`. The app prepares timestamped XYZI scans and IMU replay
  from the authors' ROS recordings.
- Driving SLAM Test with Livox MID360: CC BY 4.0, credited to Kenji Koide
  (AIST) in `docs/examples.md`. The app extracts LiDAR and IMU from the
  publisher's ROS 2 SQLite recording for replay.
- Patchwork++ sample scans: retain the source repository's applicable terms
  and attribution described in `docs/examples.md`.

In particular, commercial permission for the original application code does
not remove noncommercial restrictions from example data or derived media.

The archived Elevator-LIO Office1 excerpt from earlier releases retains its
CC BY 4.0 license and the attribution to Yifan Zhang et al. in the archive.

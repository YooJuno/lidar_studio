# Example datasets

## In-app recordings — no account required

Select **Open → Examples** below the **Scan Viewer** canvas, choose a scene, then **Download and open**. Use **Recordings** in the same panel to switch between registered captures.
The information icon beside each example shows its capture details, source, file contents and IMU availability. **Included data** describes the files saved by the app for that example.

| Recording | Sensor and scene | Playback | Download |
| --- | --- | --- | --- |
| AIST Driving SLAM Test | MID-360 and built-in IMU, outdoor road | 2,772 scans · 4:37 | 517 MB |
| Elevator-LIO Campus1 | MID-360 and built-in IMU, extended multi-floor campus route | 2,808 scans · 4:41 | 1.09 GB |
| Elevator-LIO Dormitory1 | MID-360 and built-in IMU, dormitory elevator | 989 scans · 1:39 | 384 MB |
| Elevator-LIO Campus3 | MID-360 and built-in IMU, campus elevator | 1,379 scans · 2:18 | 535 MB |
| Elevator-LIO Office2 | MID-360 and built-in IMU, office elevator | 1,095 scans · 1:49 | 424 MB |
| Elevator-LIO Mall1 | MID-360 and built-in IMU, shopping mall elevator | 2,066 scans · 3:27 | 801 MB |
| GrandTour ETH-2 · ETH Zurich main building | ANYmal D with Hesai XT32 and ADIS IMU, indoor hall with pedestrian traffic | 4,306 scans · 7:10 | 2.51 GB |
| GrandTour ALB-3 · Albisgütli forest | ANYmal D with Hesai XT32 and ADIS IMU, muddy trail and uneven ground | 2,217 scans · 3:42 | 1.34 GB |
| GrandTour SPX-1 · Industrial site | ANYmal D with Hesai XT32 and ADIS IMU, outdoor structures and metal stairs | 3,866 scans · 6:26 | 1.66 GB |
| Toronto road traffic | Velodyne Alpha Prime 128, vehicle-mounted, with cars, pedestrians and cyclists | 575 frames · 60 s | 2.43 GB |
| Toronto pedestrian crowds | Velodyne Alpha Prime 128, vehicle-mounted, with a dense pedestrian group | 191 frames · 20 s | 798 MB |
| Snow-covered drive | Velodyne Alpha Prime 128, vehicle-mounted, on a snow-covered Toronto route | 280 frames · 29 s | 1.49 GB |
| Hong Kong roundabout | Innovusion Jaguar 300, fixed at a roundabout entrance | 600 frames · 60 s | 1.51 GB |
| Roadside intersection | RoboSense 125-beam solid-state, fixed, with cars, pedestrians and cyclists | 1,162 frames · 1:56 | 1.20 GB |
| Mid-block road | RoboSense 32-beam blind-spot, fixed, on the road linking the HeightFusion++ intersections | 1,161 frames · 1:56 | 521 MB |
| Indoor pedestrians | Velodyne VLP-16, with two annotated pedestrians in the source clip | 172 frames · 18 s | 27 MB |
| Indoor human motion | SOS LAB ML-X, 120° × 35° | 1,200 frames · 60 s at 20 Hz | 29 MB |

- **Driving SLAM Test** uses Kenji Koide's outdoor road recording from AIST under [CC BY 4.0](https://creativecommons.org/licenses/by/4.0/). The app prepares timestamped XYZI scans and matching MID-360 IMU from the publisher's ROS 2 SQLite archive. [Recording](https://doi.org/10.5281/zenodo.14841855)
- **Elevator-LIO** downloads five of the authors' ROS 1 recordings. LiDAR Studio groups high-rate sub-scans into roughly 10 Hz frames, reads the built-in IMU, and uses the published IMU-to-LiDAR rotation. The recordings retain Yifan Zhang et al.'s [CC BY 4.0](https://creativecommons.org/licenses/by/4.0/) license. [Recordings and calibration](https://huggingface.co/datasets/xiaofan0100/Elevator-LIO-Dataset) · [Paper](https://arxiv.org/abs/2605.24495)
- **GrandTour** uses the publisher's full motion-compensated Hesai stream and its separate ADIS16475‑2 accelerometer and gyro stream. The app retains scan timestamps, uses the published sensor rotations, and matches each frame to nearby IMU samples for **Align → IMU leveling**. The sensor streams have slightly different durations, so leveling is unavailable where the IMU recording ends before the LiDAR. Reopen a previously downloaded GrandTour example through **Open → Examples** to receive the additional IMU file and reuse the existing scans. Allow up to 7.3 GB of free space while preparing ETH-2. The cached conversions retain Frey et al.'s [CC BY-SA 4.0](https://creativecommons.org/licenses/by-sa/4.0/) data license. [Dataset and citation](https://grand-tour.leggedrobotics.com/) · [Pinned source files](https://huggingface.co/datasets/leggedrobotics/grand_tour_dataset/tree/af6b6dd6f91696f8ec8c98134e195514834911b2)
- **Boreas Objects** and **Boreas** are published by the University of Toronto’s Autonomous Space Robotics Lab under CC BY 4.0. The first two recordings use separate contiguous sections of `boreas-objects-v1`. The winter recording uses `boreas-2021-01-26-11-22`. Playback runs at 9.64 Hz. The cache keeps XYZ and intensity from the six-field source scans. The display uses the published LiDAR-to-Applanix heading and an estimated vertical offset. [Boreas data and license](https://registry.opendata.aws/boreas/) · [Publisher data format](https://github.com/utiasASRL/pyboreas/blob/master/DATA_REFERENCE.md)
- **HeightFusion++** uses the authors’ 6701 and 6693 roadside releases under CC BY 4.0. These replay in publisher frame order at the nominal 10 Hz rate. The 6701 profile widens the ground seed search to reach the road from the fixed sensor. The 6693 clip starts at frame `000001` because frame `000000` uses a different vertical origin. [Publisher paper](https://doi.org/10.1038/s41597-026-08810-y) · [Intersection](https://doi.org/10.6084/m9.figshare.34554918) · [Mid-block road](https://doi.org/10.6084/m9.figshare.34556145)
- **UrbanV2X roundabout** uses the original PCD scans from `hkstp_l_01/roadside/rsi2`, with an initial alignment fitted to the recorded road. It shares UrbanV2X’s CC BY-NC-SA 4.0 license. [Sensor and scene](https://polyu-taslab.github.io/UrbanV2X/sensors/) · [Source scans](https://huggingface.co/datasets/polyutaslab/UrbanV2X/tree/71a5320fd03b42026fd2b6154ae9e84653c9de08/hkstp_l_01/roadside/rsi2/lidar)
- **L-CAS People** uses the authors’ 172-frame example at 9.54 Hz under CC BY-NC-SA 4.0. The preset levels the recorded indoor floor. [University of Lincoln dataset](https://lcas.lincoln.ac.uk/wp/research/data-sets-software/l-cas-3d-point-cloud-people-dataset/) · [Author sample](https://github.com/yzrobot/cloud_annotation_tool#test-examples)
- **MOVIN** uses frames 1915–3114 from the authors’ indoor locomotion recording. The app downloads the relevant compressed HDF5 member directly from the publisher’s archive and converts it to a 20 Hz scan sequence. The release contains human XYZ points after background filtering. The cache uses the authors’ Z-up visualization coordinates. Use 3D to inspect the motion. The source provides no intensity or raw sensor sweep. The dataset is for non-commercial research and education under CC BY-NC 4.0. [Capture setup](https://arxiv.org/html/2309.09314#S3) · [Author download and license](https://github.com/MOVIN3D/ELMO_SIGASIA2024#download-datasets)

For the MID-360 and GrandTour examples, **Download and open** prepares both LiDAR and IMU before opening the recording. Standalone builds perform the whole operation in the app without a ROS installation. For annotations and other modalities, refer to the source datasets.

### Ouster packet captures

| Recording | Sensor and view | Frames at approx. 10 Hz | Download |
| --- | --- | --- | --- |
| Ouster urban drive, wide view | OS0-128, 360° × 92°, dual returns | 201 · 20 s | 158.51 MB |
| Ouster urban drive, low bandwidth | OS1-128, 360° × 43°, single return | 258 · 26 s | 99.01 MB |
| Ouster urban drive, long range | OS2-128, 360° × 22°, dual returns | 201 · 20 s | 200.03 MB |

The [Ouster SDK recordings](https://docs.ouster.com/sdk-docs/0.5.1/sample-data.html) are vendor PCAPs with matching calibration JSON under [CC BY-NC-SA 2.0](https://creativecommons.org/licenses/by-nc-sa/2.0/). LiDAR Studio keeps the original LiDAR and IMU packets and calibration. PCAP playback decodes LiDAR packets only. Once unpacked, the recordings take roughly 140–426 MB on disk.

The app checks the archive and unpacked files against pinned SHA-256 checksums. Prepared recordings open offline and contain no extra copy of the ZIP. **Delete download** removes the selected cache and closes its playback if open.

**Align** shows each example's reference frame. Ouster examples use their calibrated sensor axes. **Example default** restores the preset and **Save profile** remembers edits for that sensor profile. Set the scan's vertical position with **Align → Z offset** and the floor height in aligned coordinates with **Ground → Expected ground Z**.

### UrbanV2X lengths

| Sensor | Channels / view | 30 s · 300 frames | 60 s · 600 frames | Sequence |
| --- | --- | --- | --- | --- |
| Velodyne HDL-32E | 32 · 360° | 434.24 MB | 859.74 MB | `hkstp_s_01` |
| Hesai XT32 | 32 · 360° | 921.6 MB | 1.8432 GB | `hkstp_s_01` |
| Hesai AT128P | 128 · forward 120° | 2.3046 GB | 4.6092 GB | `hkstp_s_02` |

The six-frame **Patchwork++ quick preview** (11.93 MB) remains available. The default is the **Velodyne HDL-32E, 30 seconds**. The chooser shows each scene, sensor model, channel count, duration and download size.

**UrbanV2X** is a real outdoor driving dataset published by **TAS Lab, The Hong Kong Polytechnic University**. Source sequences, approximately 310 and 379 seconds long, are available from the [official download page](https://polyu-taslab.github.io/UrbanV2X/download/) and [publisher's Hugging Face repository](https://huggingface.co/datasets/polyutaslab/UrbanV2X). [Sensor mounting and specifications](https://polyu-taslab.github.io/UrbanV2X/sensors/).

The app pins source revision `71a5320fd03b42026fd2b6154ae9e84653c9de08`. Each selection starts at its sensor's first scan and contains consecutive 10 Hz frames. HDL-32E and XT32 share the same collection session, with different scan timestamps and mounting positions; AT128P is from a different session. These clips are not a synchronized sensor-comparison benchmark.

Original BIN rows contain six little-endian float32 fields, `x, y, z, intensity, channel, dt`. Each original scan is checked against its published SHA-256, then converted to four-field XYZI without changing XYZ or intensity values. Converted scans have separate pinned checksums. Channel and per-point time are omitted; filenames retain the original scan timestamps. Cached scans occupy two-thirds of the download size. This example supplies LiDAR only, without IMU, poses or ground-truth annotations.

Each sensor profile initializes **Align** using its published LiDAR-to-IMU mount rotation:

| Profile | Yaw / pitch / roll (degrees) | Calibration source |
| --- | --- | --- |
| `example-hdl32` | 1.99441 / 0.04641 / 0.15235 | [`s_01`, Velodyne → IMU](https://huggingface.co/datasets/polyutaslab/UrbanV2X/blob/71a5320fd03b42026fd2b6154ae9e84653c9de08/hkstp_s_01/calib/extrinsics/extrinsics_velodyne_imu.yaml) |
| `example-xt32` | −178.28761 / 0.30224 / 21.37109 | [`s_01`, XT32 → IMU](https://huggingface.co/datasets/polyutaslab/UrbanV2X/blob/71a5320fd03b42026fd2b6154ae9e84653c9de08/hkstp_s_01/calib/extrinsics/extrinsics_hesai1_imu.yaml) |
| `example-at128` | 90.57078 / 0.71492 / −0.09157 | [`s_02`, AT128P → IMU](https://huggingface.co/datasets/polyutaslab/UrbanV2X/blob/71a5320fd03b42026fd2b6154ae9e84653c9de08/hkstp_s_02/calib/Extrinsics/LiDAR-IMU/at128p_to_imu.yaml) |

These are initial mount corrections, without modifying cached XYZ. They are not world-frame leveling or motion compensation; full extrinsic translations are not applied. The usual first-scan ground-height estimate remains in use. Adjust **Align** as needed for the scene.

Downloads run in the background with four reused HTTPS connections, **ETA**, **Cancel / Esc** and **Retry**. Completed scans survive cancellation; invalid or incomplete scans are never opened. Selecting the other length reuses matching verified scans through hard links where supported, or local copying. Subsequent opens work offline once that selection is complete.

The chooser shows **Saved: N / total frames** and the cache size. Use **Open saved recording** to reopen a completed download, or **Delete download** to remove that selected sensor/length from the app cache. Deleting the currently displayed example closes its playback first. Other sensors, other lengths, original recordings, exported datasets and profiles are retained. Shared scans occupy disk space until the last cached length referencing them is removed. You can download a deleted selection again. Deletion and cache inspection run on a reusable background worker. Four source and conversion buffers/temporary files are allowed at a time; the app does not load the entire recording into RAM.

The default cache root is `~/.local/share/lidar_viewer/examples` on Linux, `%LOCALAPPDATA%\LiDARViewer\examples` on Windows, or `~/Library/Application Support/LiDARViewer/examples` on macOS. An absolute `XDG_DATA_HOME` overrides the data location. Subfolders use `urbanv2x-{hdl32,xt32,at128}-{30s,60s}-v1`; the quick preview uses `driving-v1` and profile **example**.

UrbanV2X data and these XYZI conversions retain the source **[CC BY-NC-SA 4.0](https://creativecommons.org/licenses/by-nc-sa/4.0/)** license: attribution, non-commercial use and share-alike. Cite **Qijun Qin et al., “UrbanV2X: A Multisensory Vehicle-Infrastructure Dataset for Cooperative Navigation in Urban Areas,” ITSC 2025**, DOI [10.1109/ITSC60802.2025.11423762](https://doi.org/10.1109/ITSC60802.2025.11423762), when using the data in research. Dataset files are downloaded into the user cache, separately from the app's software license.

The six-frame [Patchwork++ quick preview](https://github.com/url-kaist/patchwork-plusplus/tree/3e6903a1d5537a4cc2ace897b0bbb98a92d6014c/data) uses the first scans of [KITTI Odometry sequence 00](https://www.cvlibs.net/datasets/kitti/eval_odometry.php) from Karlsruhe, Germany. The README animations use KITTI Raw. See [animation source and recording details](media/SOURCE.md).

## Full KITTI Raw sequence

The examples use **KITTI Raw**, sequence **2011_09_26_drive_0005_sync**. Its Velodyne scans are outdoor driving point clouds stored as binary XYZI arrays, so LiDAR Studio can open them directly without converting them to ROS bags.

### 1. Download the sequence

1. Open the [official KITTI Raw page](https://www.cvlibs.net/datasets/kitti/raw_data.php) and sign in or register. KITTI currently requires a login for dataset downloads.
2. Find **2011_09_26_drive_0005** and download **synced+rectified data**. The archive is named `2011_09_26_drive_0005_sync.zip`.
3. Extract the archive. Only `velodyne_points/data/*.bin` is needed for this example; camera images and separate calibration files are not required for point cloud viewing.

KITTI is provided by Andreas Geiger, Philip Lenz, Christoph Stiller and Raquel Urtasun. The dataset is licensed under [CC BY-NC-SA 3.0](https://creativecommons.org/licenses/by-nc-sa/3.0/); see the [official copyright and citation](https://www.cvlibs.net/datasets/kitti/).

#### Linux / macOS

From the repository root, with the ZIP in your Downloads folder:

```bash
mkdir -p dataset
unzip "$HOME/Downloads/2011_09_26_drive_0005_sync.zip" \
  '2011_09_26/2011_09_26_drive_0005_sync/velodyne_points/*' -d dataset

./build/lidar_studio \
  dataset/2011_09_26/2011_09_26_drive_0005_sync/velodyne_points/data --play
```

On Ubuntu, install `unzip` if needed. With an installed Ubuntu package, replace `./build/lidar_studio` with `lidar_studio`. For a macOS app bundle, use `"./LiDAR Studio.app/Contents/MacOS/lidar_studio"` from the folder containing the app.

#### Windows PowerShell

From the folder containing the extracted `lidar_studio.exe`:

```powershell
Expand-Archive -LiteralPath "$HOME\Downloads\2011_09_26_drive_0005_sync.zip" -DestinationPath .\dataset

.\lidar_studio.exe `
  .\dataset\2011_09_26\2011_09_26_drive_0005_sync\velodyne_points\data --play
```

You can also launch the app and use **Open → Open file** below the **Scan Viewer** canvas to select a single `.bin` scan. Opening the `data` folder on the command line loads the scan sequence for playback. Use **Dataset → Samples** to browse exported samples and labels.

### 2. Explore the recording

- Use **Space** to pause/resume and **←/→** to move between scans. KITTI Raw records at **10 Hz**; set the playback rate to `10.0 fps` for that scan rate.
- Switch between **3D** and **2D**. Rotate or zoom the view to inspect parked vehicles, roadside structures and the road surface.
- Open **Ground**, enable **Classify ground** and select **FugSeg**, **GSeg3D** or **Patchwork++**. Compare **Ground only** and **Obstacles only** on the same paused frame.
- Open **Objects** and select **Euclidean 3D (clusters)** to inspect geometric obstacle groups. These groups do not assign vehicle/person classes.

### 3. Reproduce the screenshots

The KITTI screenshots use the zero-based scan index **41**, file `0000000041.bin` from this sequence:

```bash
./build/lidar_studio \
  dataset/2011_09_26/2011_09_26_drive_0005_sync/velodyne_points/data/0000000041.bin
```

![FugSeg ground classification on KITTI Raw scan 41](images/kitti-ground.png)

For the ground view, enable **FugSeg**, select **All points** and choose **Uniform** coloring in **View**. Classified ground is red. Camera position and grid settings can be adjusted independently.

For the ROI view, choose **ROI → Display ROI**, draw a region around a vehicle in 2D and name it. Use **Export points…** to choose the coordinate system, class-name hint and output folder; use **Ctrl+E** for subsequent single-frame exports. Open the output folder in **Samples** to inspect the cropped points.

### 4. Try learned detection

From a source checkout, install the optional models, then open the same scan with detection enabled:

```bash
python3 tools/setup_detector.py
./build/lidar_studio \
  dataset/2011_09_26/2011_09_26_drive_0005_sync/velodyne_points/data/0000000041.bin --detect
```

In **Objects**, choose **CenterPoint tiny (fast)** and `Min score = 0.60` for the model settings used below. AWML ShortRange is also available. The CPU runtime works without a GPU; `python3 tools/setup_detector.py --cuda` installs the optional NVIDIA runtime.

![Actual CenterPoint tiny predictions on KITTI Raw scan 41](images/kitti-detection.png)

These are model predictions and manually placed ROI regions, not KITTI ground-truth annotations or an accuracy benchmark. KITTI OXTS IMU text files and tracklet XML are not automatically imported by this BIN example. For supported annotation formats, see the [detailed guide](guide.md#데이터셋-열람과-학습).

[Dataset credit and screenshot license](images/README.md).

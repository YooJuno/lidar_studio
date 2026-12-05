# Native public datasets

On Windows, Linux and macOS, open the extracted folder in **Scan Viewer** to compare
ground methods and learned detectors. Open the same folder in **Samples** to
inspect supplied annotations in their original sensor coordinates. No conversion
script, Python or ROS is needed for these readers. Download links are also in
the Samples open dialog; datasets that require registration must be downloaded
under the publisher's terms.

| Dataset | Open folder | Samples annotations |
| --- | --- | --- |
| SemanticKITTI | Dataset root, `sequences`, a sequence, or `velodyne` | Binary `labels/*.label`, original semantic IDs and class names |
| KITTI Object | Dataset root or `training` | `label_2/*.txt`, transformed using matching `calib/*.txt` |
| nuScenes | Dataset root or `samples/LIDAR_TOP` | XYZI and ring point records; object tables remain in the separate nuScenes benchmark importer |

## SemanticKITTI

Keep `sequences/00/velodyne/000000.bin` and
`sequences/00/labels/000000.label` together. The reader extracts semantic IDs
from the lower 16 bits of each uint32 label; the upper instance ID is not treated
as a class. Missing labels leave the points viewable. Mismatched label counts
show an error, and invalid XYZ points are removed from points and labels in
lockstep. Voxel-completion files under `voxels/` are excluded from point scans.

The original raw IDs are preserved, including moving classes. They are not
silently remapped to a network's training IDs. [Official format and downloads](https://www.semantic-kitti.org/dataset.html).

## KITTI Object

Keep `training/velodyne/000001.bin`, `training/label_2/000001.txt` and
`training/calib/000001.txt` together. The reader uses `R0_rect` and
`Tr_velo_to_cam` to convert camera annotations to the stored LiDAR coordinates,
including the change from bottom center to geometric center. Studio displays
yaw-oriented boxes. `DontCare` is a 2D ignore region and is excluded from 3D
boxes. Labels without valid matching calibration report an error.

Deleting a sample in Samples moves its points and per-frame label to the local
recovery folder. Shared calibration is preserved; Undo restores the sample.
[Official object benchmark and devkit](https://www.cvlibs.net/datasets/kitti/eval_object.php?obj_benchmark=3d).

## nuScenes

nuScenes LiDAR records contain **five float32 values**, `x, y, z, intensity,
ring`, unlike KITTI's four. The reader consumes the ring field without shifting
XYZI. The capture timestamp is read from the standard microsecond filename and
used for playback and tracking cadence.

Opening the dataset root selects `samples/LIDAR_TOP` keyframes and excludes
camera, radar, map and label payloads. For intermediate scans, open
`sweeps/LIDAR_TOP` explicitly. The existing perception benchmark imports scene
metadata, boxes, calibration and LiDARSeg labels separately for quantitative
evaluation; this point reader does not fabricate annotations from detections.
[nuScenes download](https://www.nuscenes.org/nuscenes) · [Benchmark guide](benchmark.md).

## Models and sensor compatibility

All six object detectors can be selected in Scan Viewer on these clouds. The
CenterPoint variants consume aligned XYZ. TransFusion requires original
8-bit-scale reflectivity and reports normalized or missing reflectivity instead
of inventing an intensity conversion. Sensor height and alignment still need to
match the scene. Sigma uses mean box predictions; its variance and velocity
outputs do not replace Studio's tracker measurements.

Opening data for review does not make it an arbitrary model's training set.
The Train workspace retains each adapter's label-schema and split validation.
Dataset licenses remain with their publishers; imported data is not covered by
LiDAR Studio's MIT code license.

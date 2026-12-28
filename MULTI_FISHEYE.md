# Multi-fisheye and spherical patch notes

SPHERE-LIVO extends FAST-LIVO2 with separate camera models, image frames and
extrinsics for synchronized equidistant fisheye cameras. It supports raw and
JPEG-compressed ROS images. `multi_fisheye/frame_stride` samples complete rig
groups, rather than sampling each camera independently; `multi_fisheye/frame_phase`
(0 .. stride-1, default 0) chooses which group of each stride is kept, so that
repeated runs can use different but equally valid image subsets.

## Calibration

Copy `config/multi_fisheye.template.yaml` and fill in the topics, image sizes,
intrinsic/distortion parameters and extrinsics. The template is intentionally
invalid. `Rcl` is a row-major rotation and `Pcl` is a translation mapping LiDAR
coordinates into camera coordinates. These are not IMU-to-camera transforms.

`cam_model: EquidistantCamera` uses the vikit model and expects a calibrated field
of view below 180 degrees (see below for wider lenses). Camera timestamps
must share a clock; the single global image offset cannot correct independent
camera clock offsets. Fixed camera exposure and synchronized global-shutter
images are recommended. The inherited single exposure state is disabled in
multi-fisheye mode.

```bash
roslaunch fast_livo mapping_multifisheye.launch \
  lidar_config:=/absolute/path/to/lidar_imu.yaml \
  rig_config:=/absolute/path/to/rig.yaml
```

The launch file loads the LiDAR and rig files, then the shared method
configuration `config/sphere_method.yaml`. Keep method parameters out of the rig
file; pass `ablation:=<name>` to overlay a file from `config/ablation`.

## Repeatable starts

FAST-LIVO2 discards IMU messages and images until the first LiDAR scan arrives,
so replays of one bag start from slightly different IMU data and their
trajectories differ. SPHERE-LIVO decides by time stamps instead
(`include/start_gate.h`): IMU data after the start of the first scan and images
after its end are used, whatever the arrival order. Start `rosbag play` with
`--wait-for-subscribers` so that no message is lost at the beginning.

Known limitation: gravity and the accelerometer scale come from the first 30 or
so IMU messages. If the rig moves then, a run can diverge later (one of six
Newer College stairs runs). Start recordings with the rig at rest.
`imu/init_acc_sigma` sets the initial standard deviation of the accelerometer
bias and gravity; larger values fixed that sequence but broke another
(`docs/stairs_divergence_check.md`).

## Unsynchronized cameras

`multi_fisheye/time_compensation: true` (default false) handles rigs whose
cameras are not hardware triggered. The filter state refers to the group time
(the mean capture time of the group); each camera's image is taken dt earlier
or later. For each camera the body pose is extrapolated over dt with the
current bias-corrected angular rate and velocity, and the result is folded into
that camera's IMU-to-camera extrinsic for the frame
(`include/camera_time_compensation.h`). Free-running cameras have no common
trigger, so any images inside the `sync_tolerance` window may form a group;
keep the window below the camera period so that each camera contributes one
image per group. The timing CSV column `camera_time_offsets_ms` logs each dt.
The last timing CSV column `camera_accepted` logs how many patches each
camera kept in the final linearization of the visual update (camera order,
";"-separated); divide by `camera_quotas` for a per-camera acceptance rate and
use `guard_status` to keep only committed updates.

## Pinhole cameras

Set `cam_model: Pinhole` with the OpenCV coefficients `cam_d0`..`cam_d3` (k1, k2,
p1, p2) in place of `k1`..`k4`. One camera is enough (`camera_count: 1`). Pixels
are projected with distortion; the Jacobian ignores it, as in FAST-LIVO2.

## Lenses wider than 180 degrees

Set `cam_model: WideFisheyeCamera` and keep the Kannala-Brandt (equidistant
k1..k4) calibration, for example from Kalibr `pinhole-equi`. Add
`max_incidence_deg`, the largest angle between a ray and the optical axis that
lies inside the valid image circle (half the usable field of view, e.g. 100 for
200 degrees). Choose it a few degrees inside the image circle so patch gradients
do not touch the black border.

This model (`include/wide_fisheye_camera.h`) projects with
`theta = atan2(sqrt(x^2 + y^2), z)` and back-projects to unit bearings, so rays
behind the image plane are valid. In the spherical path, visibility becomes
"range > kMinDepth and inside the incidence cone" instead of "depth z > kMinDepth",
and the projection Jacobian is taken with respect to the 3D point directly. For
rays in front of the camera it produces the same pixels as `EquidistantCamera`;
with `EquidistantCamera` the code path is unchanged.

Limits: spherical patch mode only (rejected at startup otherwise); the polynomial
must be strictly increasing up to `max_incidence_deg` (checked at startup); there
is no vignetting model. `test/test_wide_fisheye_camera.cpp` checks agreement with
the vikit model, round trips and the Jacobian up to 105 degrees.

## Local LiDAR map

`local_map/half_map_size` follows the FAST-LIVO2 convention and counts **voxels**:
with 0.5 m voxels, `half_map_size: 30` keeps +/-15 m. Set
`local_map/half_map_size_m` to give the half size in meters instead (it overrides
`half_map_size`). Omni-LIVO reads its `half_map_size` in meters, so comparisons
must use `half_map_size_m` with the same value.

## Method parameters

`config/sphere_method.yaml` is the same for every dataset:

- `spherical_patch`: the spherical joint update (false: per-camera FAST-LIVO2).
- `shared_spherical_map`, `spherical_geometry_support`,
  `spherical_shared_brightness`, `information_selection`: one switch per
  contribution, all true for SPHERE-LIVO and used only for ablations.
- `fisheye_jacobian`: true linearizes photometric residuals with the Jacobian of
  the actual fisheye projection; false (ablation `pinhole_jacobian`) uses the
  pinhole Jacobian f/z as FAST-LIVO2 and Omni-LIVO do. The timing CSV logs the
  incidence angle of the selected patches (`selected_incidence_p50/p90`,
  `selected_high_incidence_ratio` above 60 degrees).
- `multi_view_appearance` (default false, under test): besides the appearance
  recorded at insertion, a patch keeps up to three extra reference appearances
  from viewing directions at least 15 degrees apart. They are written after
  committed visual updates when the new sample agrees with the matched
  reference (ZNCC >= 0.9, canonical MSE <= 100); each observation is matched
  against the closest stored direction. Geometry never changes. The timing CSV
  logs `appearance_writes` and `extra_view_ratio`.
- `visual_pose_only` (default false, under test): Schmidt visual update. The
  photometric step uses the marginal pose prior and changes only the pose;
  velocity, IMU biases and gravity keep their estimates and covariance, so a
  visual bias cannot leak into the gyro or accelerometer bias
  (`include/schmidt_pose_update.h`).
- `spherical_min_zncc`, `max_active_cameras`, `total_patch_budget`,
  `spherical_map_max_points`: correspondence gate, cameras and observations per
  update, and map size.
- `vio/img_point_cov`, `vio/patch_size`, `vio/max_iterations`: photometric noise,
  patch size and iterations of the joint update.

Logging only: `debug/patch_dump: true` (default false) writes every selected
patch of every frame to `Log/result/<seq_name>_patches.csv`
(`timestamp,camera,u,v,incidence_deg`). `scripts/plot_comparison_figures.py`
turns these files into patch overlays and incidence histograms;
`scripts/omni_patch_dump.diff` adds the same log to Omni-LIVO.

Everything else is fixed in `include/sphere_constants.h` or derived from the
budget: the selection shortlist is three candidates per budgeted observation and
each camera inserts a quarter of the budget into the map per frame. The Huber
threshold (20), brightness bias prior variance (100) and insertion texture
threshold (100) are fixed intensities and deliberately do not follow
`vio/img_point_cov`.

Patch rays intersect local LiDAR planes to form surface samples. Candidate
matching and photometric gates reject unsuitable observations. The budgets limit
selected work; decoding, probing and LiDAR processing still contribute to total
runtime. For implementation details see `src/vio.cpp` and `include/spherical_*.h`.

## Operational limits

Strict timestamp grouping requires all configured cameras. A missing camera can
stall the mapping loop. Queues are bounded and can drop old images under load.
The debug image shows camera 0. The inherited COLMAP exporter assumes pinhole
images and must remain disabled for fisheye configurations. This implementation
does not add loop closure. See README.md for build, output and evaluation steps.

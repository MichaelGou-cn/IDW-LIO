<div align="center">

<h1>IDW-LIO</h1>

<strong>Inverse Density Weighting for Degeneracy-Robust Point Cloud Registration in Information Imbalance Scenarios</strong>

LiDAR–inertial odometry for corridors, tunnels, and other environments with uneven directional constraints.

[Manuscript (PDF)](docs/assets/idw-lio-manuscript.pdf) · [Demos](#demos) · [Method](#method) · [Results](#results) · [Quick start](#quick-start)

</div>

![Point-cloud results from the IDW-LIO evaluation](docs/assets/figures/overview.webp)

## Demos

### Project overview

The 8:17 paper presentation explains the method and benchmark results with English narration and embedded English captions. The four complete sequence demos begin at 2:55.

This video uses an edited version of [Wallpaper](https://incompetech.com/music/royalty-free/index.html?isrc=USUAN1100843) by Kevin MacLeod (incompetech.com), licensed under [CC BY 4.0](https://creativecommons.org/licenses/by/4.0/).

[![Watch the IDW-LIO paper presentation](docs/assets/demos/overview.webp)](docs/assets/demos/overview.mp4)

### Sequence demos

All four sequence videos show dataset playback at **12×**.

| SubT-MRS Corridor01 · 12× | Leap-SLAM Tunnel 1 · 12× |
| :---: | :---: |
| [![Watch Corridor01 at 12×](docs/assets/demos/corridor01.webp)](docs/assets/demos/corridor01.mp4) | [![Watch Leap-SLAM Tunnel 1 at 12×](docs/assets/demos/tunnel1.webp)](docs/assets/demos/tunnel1.mp4) |
| **Grape Orchard · 12×** | **Campus · 12×** |
| [![Watch Grape Orchard at 12×](docs/assets/demos/orchard.webp)](docs/assets/demos/orchard.mp4) | [![Watch Campus at 12×](docs/assets/demos/campus.webp)](docs/assets/demos/campus.mp4) |

## Method

In a long corridor, wall normals constrain motion across the corridor much more strongly than motion along it. IDW-LIO projects correspondence normals onto the horizontal plane, estimates their directional density with dual-direction soft voting, and gives greater weight to normals in sparsely represented directions. Normalizing the weights preserves their total. The method relies on sparse but nonzero geometric support in the weak directions.

The same weighting feeds two estimators. [**IDW-LIO-F**](src/IDW-LIO-F/) uses an iterated extended Kalman filter with optional subvoxel-statistics normal estimation. [**IDW-LIO-O**](src/IDW-LIO-O/) applies the weighting in least-squares optimization. Both run through the [shared ROS launch file](src/idw_lio/launch/idw_lio.launch).

![IDW-LIO pipeline from correspondence normals and directional weighting to the filter and optimizer](docs/assets/figures/pipeline.webp)

## Results

The evaluation covers 16 public and self-collected sequences. The table shows the IDW-LIO-F results for the four demo sequences. APE RMSE is the root mean square of absolute pose error after SE(3) alignment. The Leap-SLAM evaluation measures absolute error in start-to-end length against an RTK reference.

| Sequence | Metric | Error |
| :--- | :--- | ---: |
| SubT-MRS Corridor01 | APE RMSE | 1.124 m |
| Leap-SLAM Tunnel 1 | Absolute start-to-end length error | 1.320 m |
| Grape Orchard | APE RMSE | 0.232 m |
| Campus | APE RMSE | 0.285 m |

On Corridor01, inverse density weighting lowered the mean horizontal condition number from **4.602 to 1.195**. This comparison uses the largest condition number within each of 2,768 matched frames. IDW-LIO-F ranked in the top two for APE RMSE on all ten SubT-MRS and GEODE sequences in the benchmark comparison. The [manuscript](docs/assets/idw-lio-manuscript.pdf) includes the full comparisons, ablations, and runtime breakdown.

## Quick start

### Build

The Catkin workspace contains the shared `idw_lio` launch package, the filter `idw_lio_f`, and the optimizer `idw_lio_o`. Use Ubuntu 20.04 with ROS Noetic, a C++17 compiler, and CMake 3.16 or newer.

Install both GTSAM 4.0.3 development packages before resolving the remaining dependencies with `rosdep`. The package versions below are for Ubuntu 20.04 (`focal`). [BorgLab GTSAM 4.0 PPA](https://launchpad.net/~borglab/+archive/ubuntu/gtsam-release-4.0)

```bash
sudo apt update
sudo apt install build-essential cmake python3-rosdep ros-noetic-catkin software-properties-common
sudo add-apt-repository ppa:borglab/gtsam-release-4.0
sudo apt update
sudo apt install libgtsam-dev=4.0.3-1ubuntu1 libgtsam-unstable-dev=4.0.3-1ubuntu1
```

Run the following from the workspace root. Initialize `rosdep` once per machine. The GTSAM key is skipped because the packages are installed above.

```bash
source /opt/ros/noetic/setup.bash
sudo rosdep init  # First-time rosdep setup only
rosdep update --include-eol-distros --rosdistro=noetic
rosdep install --from-paths src --ignore-src --rosdistro=noetic --skip-keys=gtsam -y
catkin_make -DPYTHON_EXECUTABLE=/usr/bin/python3 -DCMAKE_POLICY_VERSION_MINIMUM=3.5 -j2
source devel/setup.bash
```

### Launch

Launch one estimator at a time. Both commands default to the SubT-MRS corridor configuration. The shared entry point defaults to `variant:=f` and also accepts uppercase `F` and `O`.

```bash
# Filter-based estimator
roslaunch idw_lio idw_lio.launch variant:=f

# Optimization-based estimator
roslaunch idw_lio idw_lio.launch variant:=o
```

Start the LiDAR and IMU publishers for the selected configuration, or play a matching ROS bag in another terminal after sourcing the workspace. To evaluate Corridor01, download its ROS bag and reference trajectory, launch F with the default corridor configuration, and run `rosbag play /path/to/corridor01.bag`. [SubT-MRS dataset](https://superodometry.com/datasets)

When the bag finishes, stop the estimator and run the following from the workspace root with `evo` installed. The reported `rmse` is the root mean square of the translational absolute pose errors after SE(3) alignment. The manuscript reports the mean over three runs. [evo metrics guide](https://github.com/MichaelGrupp/evo/wiki/Metrics)

```bash
evo_ape tum /path/to/corridor01_ground_truth.tum src/idw_lio/output/idw_lio_f/trajectory.tum \
  --align --pose_relation trans_part
```

Use `config_file` to choose a YAML file from the [F configurations](src/IDW-LIO-F/config/) or [O configurations](src/IDW-LIO-O/config/). The two variants include corridor, Leap-SLAM, and campus configurations. The orchard configuration is provided for F.

For GEODE, use F with `GEODE_alpha_bridge.yaml` for Bridge01 or `GEODE_gamma.yaml` for the gamma tunnel sequences. For Leap-SLAM, use `leap-slam.yaml` and follow the start-to-end length protocol in the manuscript. [GEODE downloads](https://thisparticle.github.io/geode/) · [Leap-SLAM downloads](https://js-ch3n.github.io/leap-slam.io/)

```bash
# F with the Grape Orchard configuration
roslaunch idw_lio idw_lio.launch variant:=f \
  config_file:="$(rospack find idw_lio_f)/config/orchard.yaml"

# F with the Hesai JT128 configuration
roslaunch idw_lio idw_lio.launch variant:=f \
  config_file:="$(rospack find idw_lio_f)/config/hesai_zjg.yaml"
```

### IDW-LIO-O IMU settings

Set these two parameters independently under `lio_sam_6axis` in the O variant's YAML.

| Parameter | Values |
| :--- | :--- |
| `imuType` | `0` selects six-axis operation using the fixed `extrinsicRPY` orientation. `1` selects nine-axis operation and composes the IMU message's valid orientation quaternion with `extrinsicRPY`. |
| `transform_imu_input` | `false` expects acceleration in m/s² and angular velocity in rad/s. `true` converts g and deg/s to SI units and flips the Y and Z components. Both settings apply `extrinsicRot` to the two vectors before any unit and sign conversion. |

All shipped O configurations explicitly use `imuType: 0`. Only Campus enables `transform_imu_input` for the INS570D `/raw_imu` stream. Corridor, UGV, and Leap-SLAM use the SI input path.

<details>
<summary>Launch options and output files</summary>

| Scope | Launch arguments |
| :--- | :--- |
| Both variants | `config_file`, `rviz`, `output_directory`, `trajectory_file`, `map_directory` |
| F | `use_voxel_statistics_normal`, `tbb`, `ahrs`, `save_map` |
| O | `parallel_idw`, `sequence`, `publish_robot_state`, `rviz_fixed_frame` |

Omitted arguments use the selected variant's defaults. You can also call `roslaunch idw_lio_f idw_lio_f.launch` or `roslaunch idw_lio_o idw_lio_o.launch` directly.

Outputs go under `src/idw_lio/output/` by default.

| Variant | TUM trajectory | PCD map |
| :--- | :--- | :--- |
| F | `idw_lio_f/trajectory.tum` | `idw_lio_f/map/<scene map_name>` |
| O | `idw_lio_o/trajectory.tum` | `idw_lio_o/map/globalmap_lidar_feature.pcd` |

F saves its map at clean shutdown. Use `save_map:=false` to disable the export. For O, run `rosservice call /lio_sam_6axis/save_map "{}"` after processing the data and before stopping the nodes. O rebuilds the `sequence` subdirectory of its output directory on launch. The default sequence is `run`. Use distinct output directories to retain results from multiple runs.

Both variants use the [shared RViz configuration](src/IDW-LIO-F/rviz/idw_lio.rviz). O retains the existing `/lio_sam_6axis` parameters and topics and supplies RViz remaps for the point cloud, path, and odometry.

F always uses IDW for point-to-plane observations. With `use_voxel_statistics_normal` enabled, RViz shows the voxel-statistics normals used by IDW, with KNN plane fitting where a voxel normal is unavailable. Disabling the option stops publication to `/lio/point_normals`.

F initializes and maps with live sensor inputs or matching ROS bag topics. In `hesai_zjg.yaml`, `lio.sensor.jt128_imu: true` selects the native JT128 acceleration data, converts angular velocities from degrees per second to radians per second, and checks covariance flags and quaternion norm for usable orientations. Other scenes use their configured IMU inputs.

</details>

## Project website

Open [docs/index.html](docs/index.html) in a browser from your local checkout to preview the project page and play all five videos. After pushing the repository to GitHub, open **Settings → Pages**, choose **Deploy from a branch**, select the project branch and the `/docs` folder, then save. [GitHub Pages setup guide](https://docs.github.com/en/pages/getting-started-with-github-pages/configuring-a-publishing-source-for-your-github-pages-site)

## Acknowledgments and licenses

- **IDW-LIO-F** builds on the ROS 1 implementation of Super-LIO developed by Liansheng Wang and contributors. It retains the upstream authorship and uses commit `60b57aaac8dc397f80c56364e7ccb008c300cc29`. [Super-LIO ROS 1 source](https://github.com/Liansheng-Wang/Super-LIO/tree/60b57aaac8dc397f80c56364e7ccb008c300cc29)
- **IDW-LIO-O** builds on JokerJohn's six-axis adaptation of LIO-SAM and retains Tixiao Shan's original copyright notice. [LIO-SAM-6AXIS](https://github.com/JokerJohn/LIO_SAM_6AXIS) · [LIO-SAM](https://github.com/TixiaoShan/LIO-SAM)

The shared launch package and IDW-LIO-F use GPL-3.0-only. IDW-LIO-O uses BSD-3-Clause. The notices for bundled components include the MIT/X11 license from GeographicLib 1.49 and the Livox ROS Driver MIT license. [Shared launch license](src/idw_lio/LICENSE) · [IDW-LIO-F license](src/IDW-LIO-F/LICENSE) · [IDW-LIO-O license](src/IDW-LIO-O/LICENSE) · [Third-party notices](THIRD_PARTY_NOTICES.md)

# YOLO RGB-D perception for the car-drone simulation

This ROS 2 Jazzy package uses the [car-drone simulation](https://github.com/abdelrahmanmohamedawad1-svg/car-drone-simulation)
and its simulated D435i camera. It tests YOLO instance segmentation on Gazebo
images and lifts each mask into a 3D point cloud. It does not generate a map.

The combined launch in this repository bridges these Gazebo camera topics to ROS:

| Input | Type |
| --- | --- |
| `/car_drone/d435i/image` | RGB image, 640 × 480 |
| `/car_drone/d435i/depth_image` | 32FC1 depth image, metres |
| `/car_drone/d435i/camera_info` | Camera intrinsics |
| `/car_drone/d435i/points` | Native Gazebo 3D cloud, useful for comparison |

The camera's optical frame is `d435i_optical_frame` in the simulation SDF. This
pipeline needs RGB and depth images with matching pixels and frame IDs. It checks
both before projecting points. Coordinates stay in that optical frame: X right,
Y down, Z forward. No robot TF or odometry is needed for this test.

## Outputs

| Topic | Type | Meaning |
| --- | --- | --- |
| `/perception/points` | `sensor_msgs/PointCloud2` | Sampled depth points as XYZ. Compare with the native `/car_drone/d435i/points`. |
| `/perception/segmented_points` | `sensor_msgs/PointCloud2` | Points inside YOLO masks with RGB, class ID, instance ID, and confidence fields. |
| `/perception/overlay` | `sensor_msgs/Image` | RGB image with YOLO masks, classes, and scores. |
| `/perception/objects` | `std_msgs/String` | JSON object list with class, confidence, median 3D center, and visible XYZ extent. |

An instance ID is valid only within its frame; this node does not track objects
over time. Extents cover observed depth pixels, not hidden parts of an object.

## Handoff to the mapping team

Use `/perception/segmented_points` for detected, labeled object points and
`/perception/points` for the sampled, unlabeled scene cloud. The former is a
single cloud per processed RGB-D frame, containing all accepted YOLO instances.
Points outside YOLO masks are absent from that cloud; it is **not** a complete
semantic map of the room. The simulation's `/car_drone/d435i/points` is its
native cloud, useful as a reference for the depth projection.

| Field in `/perception/segmented_points` | ROS PointField type | Meaning |
| --- | --- | --- |
| `x`, `y`, `z` | `FLOAT32` | Point coordinates in metres in `d435i_optical_frame` |
| `rgb` | `FLOAT32` | Packed RGB sampled from the camera image; RViz can display this as RGB8 |
| `class_id` | `UINT32` | YOLO class index |
| `instance_id` | `UINT32` | Mask index for this frame only |
| `confidence` | `FLOAT32` | YOLO detection confidence for that instance |

`/perception/points` has only `x`, `y`, `z` fields. Both clouds copy the RGB
image header, so the header stamp is the image capture time. The JSON string in
`/perception/objects` includes the same `frame_id`, `stamp_sec`, and
`stamp_nanosec`; use these to match an object record to its cloud frame. Each
object record has `instance_id`, `class_id`, `class_name`, `confidence`,
`point_count`, `center_xyz_m`, and `observed_extent_xyz_m`. The center is the
median of that instance's visible 3D points. Each extent component is the
difference between the 95th and 5th percentiles on that camera axis. This is a
robust visible extent, **not** an oriented bounding box or the full physical
size. For example, a ball's measured Z extent covers the visible surface and
can be much smaller than its diameter.

All coordinates are in the camera optical frame: X points right, Y down, and Z
forward. The package does not publish a camera-to-robot or camera-to-map TF,
odometry, object tracks, or a map. A mapper must obtain the robot pose and the
camera extrinsic transform from the delivered simulation, then transform each
cloud using its own timestamp before accumulating points in a map frame. The
camera-only bridge in `car_drone_test.launch.py` does not bridge odometry.
Instance IDs can change on every frame, so do not use them as persistent map
object IDs. YOLO uses COCO categories; unknown objects and room structure have
no semantic label in this output.

The node samples every third image pixel by default and accepts depth between
0.2 and 5.0 metres. Parameters `point_stride`, `min_depth`, `max_depth`,
`confidence`, and `min_object_points` control this behavior. No point-cloud
files are written; subscribe to the topics or record a rosbag if persistent
data is needed.

In the tested Ubuntu 24.04 / ROS 2 Jazzy / Gazebo Harmonic VMware run, the
pipeline produced 22,203 raw points and 346 segmented points in one frame:
YOLO found a sports ball (160 points, confidence 0.86) and a chair (186 points,
confidence 0.26). The overlay showed masks on those scene objects. Software
rendering delivered roughly 1.3 processed cloud frames per second in that
session. These figures are an observed smoke test, not guaranteed rates or
dimensions for other runs.

| Detected object in that frame | Observed X × Y × Z extent (m) |
| --- | --- |
| Sports ball | 0.478 × 0.485 × 0.151 |
| Chair | 0.594 × 0.382 × 1.150 |

## Install from the `joe-perception` branch on the VM

The simulation requires Ubuntu 24.04, ROS 2 Jazzy, and Gazebo Harmonic. This
repository is private, so sign in with GitHub CLI before cloning it. GitHub
account passwords do not work for `git clone`. Use the `yousef604` account
that has access to this repository:

```bash
sudo apt update
sudo apt install gh curl lsb-release gnupg
gh auth login --web --git-protocol https
gh auth setup-git
git clone https://github.com/abdelrahmanmohamedawad1-svg/car-drone-simulation.git ~/car-drone-simulation
git clone -b joe-perception https://github.com/yousef604/perception-simulation.git ~/car-drone-simulation/src/gazebo_object_perception
```

Install Gazebo Harmonic's OSRF package source for the Python bindings required
by the simulation, then the ROS packages. Use a virtual environment that can
see system ROS packages so `ultralytics` and the ROS node use one Python
interpreter:

```bash
sudo curl https://packages.osrfoundation.org/gazebo.gpg --output /usr/share/keyrings/pkgs-osrf-archive-keyring.gpg
echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/pkgs-osrf-archive-keyring.gpg] https://packages.osrfoundation.org/gazebo/ubuntu-stable $(lsb_release -cs) main" | sudo tee /etc/apt/sources.list.d/gazebo-stable.list > /dev/null
sudo apt update
sudo apt install gz-harmonic python3-venv python3-colcon-common-extensions \
  python3-gz-transport13 python3-gz-msgs10 \
  ros-jazzy-ros-gz ros-jazzy-cv-bridge \
  ros-jazzy-message-filters ros-jazzy-sensor-msgs-py \
  ros-jazzy-rqt-image-view
python3 -m venv --system-site-packages ~/joe_perception_venv
source ~/joe_perception_venv/bin/activate
python -m pip install 'numpy<2' ultralytics
cd ~/car-drone-simulation
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install
source install/setup.bash
```

The repository includes the existing `yolo26n-seg.pt` weight in `models/`, so
the default launch does not download a model. Installing Python packages still
needs internet unless they are already available in the VM.

One command starts Gazebo, a camera-only ROS bridge, and the perception node.
The camera bridge does not depend on the simulation's flight-controller relay:

```bash
LIBGL_ALWAYS_SOFTWARE=1 ros2 launch gazebo_object_perception car_drone_test.launch.py world:=apartment
```

The software rendering setting helps Gazebo Harmonic display correctly in some
VMware guests. It may reduce frame rate. On a machine where accelerated Gazebo
rendering works, omit `LIBGL_ALWAYS_SOFTWARE=1`.

The `apartment` world has furniture and obstacles. For a fixed sensor check use
`world:=sensor_test`. That world has plain boxes, which a COCO-trained YOLO model
may not classify. The simulation's own apartment documentation also notes that
its simple furniture shapes may be hard for COCO YOLO. A missing detection there
does not prove that the depth projection failed; inspect the raw cloud and RGB
overlay separately. To test the model reliably, place a visually recognizable
COCO object in view or use a Gazebo model with realistic geometry and texture.

If the simulation is already running **and** its RGB, depth, and CameraInfo
topics are already bridged to ROS, launch only the perception node:

```bash
ros2 launch gazebo_object_perception perception.launch.py
```

Both launches use the packaged `yolo26n-seg.pt` by default. Override
`model_path:=/absolute/path/yolo26s-seg.pt` or `yolo26m-seg.pt` to compare models.
Adjust `confidence:=0.15` to inspect weaker predictions, with more false positives.

## Check whether YOLO works

```bash
ros2 topic hz /car_drone/d435i/image
ros2 topic hz /car_drone/d435i/depth_image
ros2 topic hz /perception/points
ros2 topic echo /perception/objects --once --full-length
ros2 run rqt_image_view rqt_image_view /perception/overlay
```

In RViz (`LIBGL_ALWAYS_SOFTWARE=1 rviz2` in the tested VMware guest), set Fixed
Frame to `d435i_optical_frame`, then add PointCloud2 displays for
`/perception/points` and `/perception/segmented_points`. To inspect the object
points alone, disable the raw cloud and leave only the segmented cloud enabled.
Set its Color Transformer to RGB8 and Size (Pixels) to 3–5. A successful object
result has a visible mask in the overlay, an object record with nonzero point
count, and points in the segmented cloud. If the raw cloud is nonempty but the
`objects` array in `/perception/objects` remains empty, the camera/depth side
works and YOLO has not recognized the rendered objects at the current
confidence.

Run the ROS-independent geometry tests with:

```bash
cd ~/car-drone-simulation/src/gazebo_object_perception
python3 -m unittest discover -s test -v
```

Sources: [simulation interface](https://github.com/abdelrahmanmohamedawad1-svg/car-drone-simulation/blob/main/src/car_drone_joint_test/INTERFACE.md),
[simulation camera bridge](https://github.com/abdelrahmanmohamedawad1-svg/car-drone-simulation/blob/main/src/car_drone_sim/config/bridge.yaml),
[YOLO segmentation outputs](https://docs.ultralytics.com/tasks/segment),
[Gazebo Harmonic Ubuntu packages](https://gazebosim.org/docs/harmonic/install_ubuntu/),
[GitHub CLI authentication](https://cli.github.com/manual/gh_auth_login).

# A2 Artifact Mapping

A ROS 2 node that turns a stream of noisy per-frame object detections into a clean,
deduplicated map of physical objects, using **temporal + spatial voting** to reject
single-frame misclassifications and stabilize each object's class label and 3D position.

Built during the **[ETH Zürich Robotics Summer School](https://robotics-summerschool.ethz.ch)**
(June 2026), where a team of five deployed a full autonomous exploration-and-perception
stack on a **Unitree A2 quadruped** for a simulated **search-and-rescue mission**.

> **Watch it run:** YOLO detections streaming in, artifacts confirmed and written to the
> map. *(video below)*
https://github.com/user-attachments/assets/8c396cef-3dd2-46cd-845d-24b9078d9029



---

## The bigger project

The task was a classic autonomous search-and-rescue problem: send a legged robot into an
**unknown environment**, have it **explore on its own**, **detect and localize objects of
interest** ("artifacts"), and **return home safely**, all onboard, from simulation through
to the real robot.

The team worked on top of the framework provided by ETH RobotX
([`ETHZ-RobotX/a2_ros`](https://github.com/ETHZ-RobotX/a2_ros)). The full stack:

| Layer | What it does | Component |
|---|---|---|
| **Localization** | Real-time pose against a live map | DLIO (Direct LiDAR-Inertial Odometry) |
| **Exploration** | Frontier-based autonomous exploration of the unknown map | TARE planner |
| **Return-to-home** | Collision-free path back to the start once the mission ends | FAR planner |
| **Detection** | Objects recognized in the onboard camera stream | YOLO |
| **3D localization** | Each detection projected into 3D | LiDAR–camera fusion + clustering |
| **Artifact mapping** | Detections fused over time into confirmed map objects | **this repo** |

This repository contains **my contribution**: the artifact-mapping layer, plus a
hardware bug fix in the shared perception package (described below).

---

## My contribution: the artifact logger

The detector emits an `ObjectDetectionInfoArray` many times per second. Individual frames
are noisy: YOLO on low-res, untextured meshes routinely flips a backpack to "umbrella" for a
frame, and the per-frame 3D position jitters. Writing raw detections to a map gives a mess of
duplicates and wrong labels.

The logger solves this with **spatial tracks + temporal class voting**:

- **Spatial clustering.** Each detection is transformed camera → `map` frame (using the
  detection's *own* timestamp, so a rotating robot doesn't smear a stationary object across
  the map) and assigned to the nearest existing *track* within a dedup radius, or seeds a new one.
- **Running-mean position.** A track's logged coordinate is the running average of all its
  sightings, not the first noisy hit, so it stays stable and drift-resistant.
- **Class voting.** Every track keeps a histogram of class votes. It is only written to the
  CSV once it has been seen **`min_sightings`** times *and* one class holds a **majority**
  (`min_dominant` fraction). The logged label is that majority class, so a one-frame fluke
  never lands in the output, and the label self-corrects as evidence accumulates.
- **Placeholder rejection.** Detections the 3D localizer couldn't place (too few LiDAR
  points in the bounding box → a `(0,0,-1)` placeholder) are dropped instead of poisoning the map.

Output is a simple `name,x,y,z` CSV in the map frame, anchored at the robot's start (0,0,0),
so every coordinate is start-relative.

Core logic lives in [`artifact_logger/artifact_logger_node.py`](artifact_logger/artifact_logger/artifact_logger_node.py)
(the `Track` class and `add_detection` / `_confirmed_name`).

### Example output

A real run over a recorded mission ([`artifacts_example.csv`](artifacts_example.csv)),
where each row is a confirmed object in the map frame, start-relative:

```csv
name,x,y,z
clock,17.0754,3.8898,0.5102
stop sign,14.9754,0.8472,0.7053
```

---

## Debugging highlight: a bug that only exists on real hardware

The perception pipeline worked flawlessly in simulation but produced **zero detections** on
the real robot. Root cause: real LiDARs return **`NaN`** for no-return rays (sky, absorptive
surfaces, max range). The ground filter's `min()` / `max()` propagated those `NaN`s and
**silently zeroed the entire point cloud**: every one of ~115k points dropped, so nothing was
ever detected. Invisible in sim (clean synthetic clouds have no `NaN`), fatal on hardware.

The fix, strip non-finite points before the ground filter:

```python
# real LiDARs emit NaN for no-return rays; filter_ground's min/max then
# become NaN and drop ALL points -> detection produces nothing on real data.
point_cloud_xyz = point_cloud_xyz[np.isfinite(point_cloud_xyz).all(axis=1)]
if point_cloud_xyz.shape[0] == 0:
    self.get_logger().warn("Point cloud all NaN/inf after filtering")
    return
```

*(This fix lives in the shared `object_detection` package, not in this repo; the snippet is
here to document the debugging work. Biggest lesson of the week: **works-in-sim ≠
works-in-field**.)*

---

## Run it

Inside the A2 workspace container, with the simulation (or a bag) and detection running:

```bash
a2 source
ros2 run artifact_logger artifact_logger_node

# or with options:
ros2 run artifact_logger artifact_logger_node --ros-args \
    -p min_confidence:=0.6 -p min_sightings:=5 -p dedup_radius:=1.0
```

### Parameters

| Parameter | Default | Meaning |
|---|---|---|
| `csv_path` | `/a2_ros_ws/bags/artifacts.csv` | output file |
| `target_frame` | `map` | frame to log in (start-relative) |
| `min_confidence` | `0.6` | ignore weak detections |
| `dedup_radius` | `1.0` | detections within this distance (m) = same track |
| `max_range` | `3.0` | ignore detections farther than this from the camera (m) |
| `min_sightings` | `5` | sightings before a track may be logged |
| `min_dominant` | `0.5` | majority class must be ≥ this fraction of votes |

---

## Acknowledgements

Team project at the ETH Zürich Robotics Summer School. The exploration/perception framework
was provided by [ETH RobotX](https://github.com/ETHZ-RobotX/a2_ros); this repository is my own
contribution (the artifact-mapping node) together with a documented hardware bug fix. Grateful
to my four teammates, the mentors, and the organizers.

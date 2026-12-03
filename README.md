# ros2_car

A delivery robot that maps a garage, finds itself on the map and drives to stations on its own, **in simulation**. Built with ROS 2 Jazzy, Gazebo Harmonic, slam_toolbox and Nav2, running in Docker. Nothing here runs on a real car.

![The car drives to the dock; a box drops into the aisle and Nav2 plans around it](media/obstacle.gif)

*Gazebo 3D view of the obstacle scenario, sped up about 5x. The box is not on the map: the lidar sees it and Nav2 plans around it.*

## What works

Every number below was measured in simulation against Gazebo's true pose of the car.

| Part | Tools | Result |
|---|---|---|
| Mapping | slam_toolbox; 2D lidar + EKF odometry (wheels + IMU gyro) | A script drives a 44.1 m loop in 296 s. slam_toolbox builds a 16.4 x 12.15 m map at 5 cm per cell, and the car ends 0.09 m from where it started |
| Localization | AMCL on the saved map | Along the full loop (two runs, same settings): mean error 0.14 to 0.15 m, 90% of the time under 0.27 to 0.30 m |
| Navigation | Nav2: NavFn planner, MPPI controller | Reaches all 4 stations (bench, printers, dock, desk), stopping 0.02 to 0.22 m from the goal |
| Unmapped obstacle | Nav2 costmap obstacle layer | A 0.6 x 0.6 x 1.0 m box drops into the aisle. The lidar marks it, the route bends around it, and the car's centre stays 0.85 to 0.95 m from the box's centre |
| Lost robot | AMCL | Starting with its guesses spread over the whole garage, the car turns in place and finds itself within 0.09 m in about 20 s |
| ArUco correction | OpenCV ArUco + solvePnP, node `aruco_relocalize` | One wall marker puts it back within 0.10 to 0.18 m in about 2 s. From a look-alike bay 4.5 m away from the truth, it comes back to 0.066 m |

![The car parked on the dock station](media/station.jpg)

*Station scenario: the car stops on the dock square.*

![Left: the car next to the dropped box. Right: the map with the box in magenta and the route bending around it](media/obstacle.jpg)

*Obstacle scenario. Left: Gazebo 3D view, the orange box is not on the map. Right: the lidar marks it (magenta) and Nav2's route (green) goes around.*

![Left: AMCL guesses spread over the whole garage. Right: after one marker, the guesses sit on the car](media/aruco_before_after.jpg)

*Lost robot. Left: AMCL's guesses (orange) cover the garage, and the car thinks it is in the office while it really is in a printer bay (green). Right: one ArUco marker later, the guesses sit on the real spot.*

## How it works

```mermaid
flowchart LR
    lidar[2D lidar] --> slam[slam_toolbox<br/>builds the map]
    lidar --> amcl[AMCL<br/>finds the car on the map]
    wheels[Wheel odometry + IMU] --> ekf[EKF<br/>robot_localization]
    ekf --> slam
    ekf --> amcl
    cam[Camera] --> aruco[aruco_relocalize<br/>marker pose]
    aruco -- /initialpose --> amcl
    slam -- saved map --> amcl
    amcl --> nav[Nav2<br/>NavFn + MPPI]
    lidar --> nav
    nav -- /cmd_vel --> drive[Diff-drive wheels]
```

![The finished map with the SLAM pose graph along the loop](media/mapping.jpg)

*The map slam_toolbox built during the loop. Teal dots: pose-graph nodes, one every 0.2 m; teal lines: links between them.*

Tuning that made the difference:

- **Nav2 stall at the goal.** The car stopped 0.23 to 0.47 m short and spun in place for minutes. MPPI's goal-angle critic made it turn to the final heading too early, and a two-wheel car cannot slide sideways. Lowering `threshold_to_consider` from 0.5 to 0.2 m lets it drive onto the spot first. The desk goal went from 502 s to 113 s.
- **AMCL.** 1000 to 3000 particles and 120 lidar beams cut the mean error on the loop from 0.200 to 0.137 m and the worst error from 1.33 to 0.53 m.
- **ArUco safety limits.** A bad correction is worse than none. The node only trusts markers within 1.5 m and 45 degrees, at most once every 5 s, and skips when AMCL already agrees within 0.3 m and 15 degrees. A single marker is weak on heading (1 to 10 degrees off), so after the jump it asks AMCL for 20 lidar updates without moving.

## Built in this project vs reused

Built in this project:
- The garage world: walls, office, 4 stations, 6 ArUco markers (`garage.sdf`, `garage.yaml`)
- The car description (URDF/xacro) around a third-party body mesh, with lidar, camera and IMU
- Launch files and all settings for slam_toolbox, AMCL, the EKF and Nav2
- `aruco_relocalize`: marker detection, pose from solvePnP, correction sent to AMCL
- Five scenarios that drive the car by script and print PASS or FAIL against the true pose

Reused: ROS 2 Jazzy, Gazebo Harmonic, slam_toolbox, Nav2 (with AMCL), robot_localization, OpenCV. The car body and the furniture are third-party 3D models (see Credits).

## The simulated car and world

![The garage from above](media/garage_top.jpg)

*The simulated garage from above: workshop, office (top right), and the 4 station squares: bench, printers, dock, desk.*

- Drive: differential drive (Gazebo DiffDrive plugin).
- Size: body 0.57 m long, 0.40 m wide, 0.57 m tall; 0.66 x 0.50 m with wheels.
- Sensors: 2D lidar at 0.675 m and a camera at 0.48 m above the floor, plus an IMU.
- Nav2 sees the car as a circle of radius 0.42 m with 0.5 m inflation. That leaves 0.18 m on each side in the 1.2 m aisles.
- World: a garage of about 16 x 12 m with a workshop, an office, 4 stations and 6 ArUco markers.

## Run it

Needs Linux with Docker and about 15 GB free. An Nvidia card is used when present.

```
./setup.sh      # builds the ros2_car:jazzy image
./run.sh        # opens a shell in the container; run it again for a second shell
cd ~/ws && colcon build --symlink-install && source install/setup.bash
```

Each scenario starts Gazebo, RViz, the stack it needs and a script that drives the car:

```
ros2 launch ros2_car_bringup scenario.launch.py scenario:=map         # build the map while driving a loop
ros2 launch ros2_car_bringup scenario.launch.py scenario:=station     # visit bench, printers, dock, desk
ros2 launch ros2_car_bringup scenario.launch.py scenario:=obstacle    # a box drops in the aisle on the way
ros2 launch ros2_car_bringup scenario.launch.py scenario:=lost        # start lost, find itself by turning
ros2 launch ros2_car_bringup scenario.launch.py scenario:=lost_aruco  # start lost, a marker fixes it
```

Add `check:=true` to run one without windows: it prints PASS or FAIL and stops by itself.

Drive it yourself: `ros2 launch ros2_car_bringup nav.launch.py`, then click "Nav2 Goal" in RViz. Or with the keyboard: `ros2 launch ros2_car_bringup sim.launch.py`, and in a second shell `ros2 run ros2_car_bringup wasd_drive.py`.

Make the map again (two shells from `./run.sh`, then save from a third):

```
ros2 launch ros2_car_bringup mapping.launch.py
ros2 run ros2_car_bringup drive_route.py --ros-args -p speed:=0.2 -p turn_speed:=0.3
./scripts/save_map.sh garage
```

## Repository layout

- `ws/src/ros2_car_description`: car model (URDF/xacro), garage world, 3D models, ArUco marker textures
- `ws/src/ros2_car_bringup`: launch files, Nav2 / AMCL / EKF / slam_toolbox settings, saved map, scenario and test scripts
- `ws/src/ros2_car_nav`: `aruco_relocalize`, the node that corrects the pose from a marker
- `ws/src/ros2_car_demo`: first ROS 2 talker/listener nodes
- `Dockerfile`, `setup.sh`, `run.sh`: the container
- `scripts/`: helpers (save the map, drop a box, change the underglow colour)

## Known limits

- The 2D lidar sees one flat slice, 0.675 m above the floor. A 0.6 m tall box was invisible to it: the car drove into it, the wheels slipped, and AMCL followed the wrong odometry. The test box is now 1.0 m tall; anything lower than the beam is still unseen.
- The saved map sits about 6 cm off the true world, so localization error rarely goes below 0.1 m. In one loop run, AMCL was 1.2 m off for 5 s at the first turn before it recovered.
- Tested only in this one simulated garage, with perfect simulated wheels and IMU.

## Next steps

- An ESP32 with micro-ROS sending real IMU data into the stack
- Reinforcement learning (PPO) for the last 30 cm of parking at a station, compared with rule-based parking

## Credits

- Car body: "ZEERY Autonomous Delivery Robot" by eltayerkebulan (Sketchfab, CC BY 4.0), recoloured and with the wheels split off.
- Lidar mesh: Hokuyo UST-10 from Clearpath's `clearpath_common` (see `meshes/LICENSE.clearpath_common`).
- Furniture and textures: Gazebo Fuel, Sketchfab and Poly Haven models; authors and licences in `ws/src/ros2_car_description/models/CREDITS.txt`.
- Built on ROS 2, Gazebo, slam_toolbox (Macenski and Jambrecic, JOSS 2021), Nav2, robot_localization and OpenCV.

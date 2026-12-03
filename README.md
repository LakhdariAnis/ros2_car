# ros2_car

A delivery robot that maps a garage, finds itself on the map and drives to stations by itself, **in simulation**. Built with ROS 2 Jazzy and Gazebo Harmonic, run in Docker. Nothing here runs on a real car.

![The car drives to the dock; a box drops into the aisle and Nav2 plans around it](media/obstacle.gif)

*Gazebo's own 3D view of the obstacle scenario, sped up about 5x. The box is not on the map: the lidar sees it and Nav2 plans around it.*

This is the ROS 2 rebuild of my earlier real-hardware car, [monocular-slam-navigation](https://github.com/LakhdariAnis/monocular-slam-navigation) (Raspberry Pi, ORB-SLAM3, one camera). That car no longer exists, so this project runs in simulation. Unlike the real car, the simulated one also has a 2D lidar.

## What works

| Part | Tools | Result (measured in simulation, against Gazebo's true pose) |
|---|---|---|
| Mapping | slam_toolbox; lidar + EKF odometry (wheels + IMU gyro) | A script drives a loop; slam_toolbox draws the garage map from the lidar and odometry |
| Localization | AMCL on the saved map | Along the full loop: mean error 0.137 m, 90% of the time under 0.265 m, worst 0.533 m |
| Navigation | Nav2: NavFn planner, MPPI controller | Reaches all 4 stations, stopping 0.02 to 0.22 m from the goal |
| Unmapped obstacle | Nav2 costmap obstacle layer | Plans around a box dropped in the aisle, staying 0.85 to 0.95 m from it |
| Lost robot | AMCL | From a wrong start, turning in place brings it back within 0.09 m in about 20 s |
| ArUco correction | OpenCV ArUco + solvePnP, my node `aruco_relocalize` | One wall marker puts it back within 0.10 to 0.18 m in about 2 s |

## The simulated car

A slate-blue delivery robot based on the ZEERY Autonomous Delivery Robot model by eltayerkebulan (Sketchfab, CC BY 4.0; see `ws/src/ros2_car_description/models/CREDITS.txt`). The model was recoloured and its wheels split off; the car is simulated only, no real ZEERY robot is involved.

- Drive: differential drive (Gazebo DiffDrive plugin).
- Size: body 0.57 m long, 0.40 m wide, 0.57 m tall; with wheels 0.66 x 0.50 m.
- Sensors: 2D lidar at 0.675 m, camera at 0.48 m above the floor, IMU.
- Nav2 sees it as a circle of radius 0.42 m with 0.5 m inflation.
- World: a garage of about 16 x 12 m with a workshop, an office, 4 stations and 6 ArUco markers.
- Lights: cyan underglow (two strips and five floor lamps). `./scripts/led.sh <cyan|white|green|amber|purple|red|off>` changes the underglow while Gazebo runs. The LED strips painted in the body mesh stay cyan. Automatic colours per state are not built yet.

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

### The map of the garage

`ws/src/ros2_car_bringup/maps/garage.pgm` is the map slam_toolbox drew of the simulated garage. A script drove the car for it, not a person: `drive_route.py` follows the `loop_route` in `worlds/garage.yaml`, steering by Gazebo's true position, while slam_toolbox builds the map only from the lidar and the wheel/IMU odometry.

Make it again (two shells from `./run.sh`, then save from a third terminal):

```
ros2 launch ros2_car_bringup mapping.launch.py
ros2 run ros2_car_bringup drive_route.py --ros-args -p speed:=0.2 -p turn_speed:=0.3
./scripts/save_map.sh garage
```

## Layout

- `ws/src/ros2_car_description`: car model (URDF/xacro), garage world, ArUco marker textures
- `ws/src/ros2_car_bringup`: launch files, Nav2 / AMCL / EKF / slam_toolbox settings, saved map, driving and test scripts
- `ws/src/ros2_car_nav`: `aruco_relocalize`, the node that corrects the pose from a marker

## Known limits

- An unmapped box can make AMCL jump: in one test run, Nav2 reported arrival at the dock while the car was really 2.65 m away. The ArUco correction targets this kind of error, but has not been tested against this case yet.
- The saved map sits about 7 cm off the true world, so localization error rarely goes below 0.1 m.
- Crossing the 1.4 m office door is slow; one test run timed out at the door until the timeout was raised.
- One marker seen head-on gives a weak heading (1 to 10 degrees off), so the node then asks AMCL to refine the pose with the lidar.
- A faint dotted line shows on the map 0.2 m outside the east wall, south of the office. It is outside the room, so the car never drives there.
- Tested only in this one simulated garage.

## Not built yet

- Stations as a ROS 2 action, and a live dashboard
- Unit tests, an end-to-end test and recorded runs (rosbag)
- An ESP32 with micro-ROS sending real IMU data (real hardware)
- Reinforcement learning (PPO) for the last 30 cm of parking at a station, compared with rule-based parking

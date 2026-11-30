# ros2_car

A car that drives itself **in simulation**, built with ROS 2 Jazzy and Gazebo Harmonic. Nothing here runs on a real car.

## The simulated car

A slate-blue delivery robot based on the ZEERY Autonomous Delivery Robot model by eltayerkebulan (Sketchfab, CC BY 4.0; see `ws/src/ros2_car_description/models/CREDITS.txt`). The model was recoloured and its wheels split off; the car is simulated only, no real ZEERY robot is involved.

- Size: body 0.57 m long, 0.40 m wide, 0.57 m tall; with wheels 0.66 x 0.50 m.
- Sensors: lidar at 0.675 m, camera at 0.48 m above the floor.
- Nav2 sees it as a circle of radius 0.42 m with 0.5 m inflation.
- Lights: cyan underglow (two strips and five floor lamps). `./scripts/led.sh <cyan|white|green|amber|purple|red|off>` changes the underglow while Gazebo runs. The LED strips painted in the body mesh stay cyan. Automatic colours per state are not built yet.

Run it: `./run.sh`, then `ros2 launch ros2_car_bringup sim.launch.py`.

## The map of the garage

`ws/src/ros2_car_bringup/maps/garage.pgm` is the map slam_toolbox drew of the simulated garage. A script drove the car for it, not a person: `drive_route.py` follows the `loop_route` in `worlds/garage.yaml`, steering by Gazebo's true position, while slam_toolbox builds the map only from the lidar and the wheel/IMU odometry.

Make it again (two shells from `./run.sh`, then save from a third terminal):

```
ros2 launch ros2_car_bringup mapping.launch.py
ros2 run ros2_car_bringup drive_route.py --ros-args -p speed:=0.2 -p turn_speed:=0.3
./scripts/save_map.sh garage
```

Known flaw: a faint dotted line shows 0.2 m outside the east wall, south of the office. It is outside the room, so the car never drives there.

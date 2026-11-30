# ros2_car

A car that drives itself **in simulation**, built with ROS 2 Jazzy and Gazebo Harmonic. Nothing here runs on a real car.

## The simulated car

A slate-blue delivery robot based on the ZEERY Autonomous Delivery Robot model by eltayerkebulan (Sketchfab, CC BY 4.0; see `ws/src/ros2_car_description/models/CREDITS.txt`). The model was recoloured and its wheels split off; the car is simulated only, no real ZEERY robot is involved.

- Size: body 0.57 m long, 0.40 m wide, 0.57 m tall; with wheels 0.66 x 0.50 m.
- Sensors: lidar at 0.675 m, camera at 0.48 m above the floor.
- Nav2 sees it as a circle of radius 0.42 m with 0.5 m inflation.
- Lights: cyan underglow (two strips and five floor lamps). `./scripts/led.sh <cyan|white|green|amber|purple|red|off>` changes the underglow while Gazebo runs. The LED strips painted in the body mesh stay cyan. Automatic colours per state are not built yet.

Run it: `./run.sh`, then `ros2 launch ros2_car_bringup sim.launch.py`.

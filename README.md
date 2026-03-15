# path_smoothing_using_ROS2

This repo contains a turtlebot commander package , with the following files:
```
├── CMakeLists.txt
├── include
│   └── turtlebot_commander
│       └── PID
│           ├── PID.cpp
│           └── PID.h
├── package.xml
└── src
    ├── path_smoothing.cpp
    ├── pid_testing.cpp
    ├── test_waypoints.cpp
    └── trapazoidal_profile_testing.cpp

```

1. PID directory : This directory implements the PID algorithm , with KP , KI and KD configurable and a scaler if needed, (scalar was added for a different project , have not removed it)
2. test_waypoints : this program simply implements a basic controller which goes to the waypoints turns and again reaches other points
3. pid_testing : PID testing implements PID algorithm to traverse through the predefined waypoints , it does not create waypoints , but ensures smooth trajectory without wobble.
4. trapazoidal_profile_testing : This program implements trapazoidal motion profile , where the robot accelarates for the 1st 1/3rd part . it stays constant in the 2nd 1/3rd part and decelarates using PID for the last 1/3rd part.
5. path_smoothing : This program implements a path smoothening algorithm , which creates a sset of waypoints in between to create a smooth trajectory , then the traversal is done using PID to ensure smooth flow between smaller waypoints.


Instruction to Launch : 
1. Launch the Gazebo World with Turtlebot with model as "waffle": `ros2 launch turtlebot3_gazebo empty_world.launch.py`
2. Run the packages and commands using : `ros2 run` 

- `ros2 run turtlebot_commander test_waypoints`
- `ros2 run turtlebot_commander trapazoidal_profile_testing`
- `ros2 run turtlebot_commander pid_testing`
- `ros2 run turtlebot_commander path_smoothing`

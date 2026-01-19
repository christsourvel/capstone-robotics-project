# robo2_team1_2025
Official repository for the 2025 Robotics 2 summer project by Team 1.

-------------------
This repository contains ROS nodes and launch files for controlling a differential-drive robot to perform three key tasks:

1. **Wall Following** – Reactive navigation using ultrasonic sensors and IMU feedback  
2. **Kalman Filtering (EKF)** – State estimation and sensor fusion
3. **Collision Avoidance** – Safe navigation with obstacle detection and evasive maneuvers 

---

## Task 1. Wall Following

This node drives the robot forward, detects obstacles, aligns with a wall, and follows it using a **PD controller**. 

### Run Instructions

Open two terminals:

**Terminal 1 – Start the robot stack**
```bash
roslaunch robot_startup master_robot.launch
```

**Terminal 2 – Start the wall follower node**
```bash
roslaunch auto_mission mobile_cpp.launch
```

## Task 2 & 3. Collision Avoidance with Kalman Filter
The system integrates:

- Kalman Filtering (EKF):
To fuse IMU and sonar data for accurate robot state estimation (pose, heading, velocity). The EKF runs together with a `pose_logger` node that records estimated poses, errors, and uncertainty values for offline analysis. Logs are currently stored into ~./ros directory.

- Collision Avoidance:
Uses the EKF-based localization together with sonar feedback to detect obstacles and execute safe maneuvers, ensuring robust navigation in cluttered environments.


### Run Instructions

Open three terminals:

**Terminal 1 – Start the robot stack**
```bash
roslaunch robot_startup master_robot.launch
```

**Terminal 2 – Start the EKF Localization node**
```bash
roslaunch auto_mission EkfLocalization.launch
```


**Terminal 3 – Start the Collision Avoidance node**
```bash
roslaunch auto_mission collision_avoidance.launch
```

## Results

### Wall Following Animation
![Wall Following with Map](docs/wall_following.gif)

### Final Occupancy Grid Map
![Final Map Wall Following](docs/final_map_wall.png)

### Trajectory Animation
![Trajectory with Map](docs/avoidance_with_map_faster.gif)

### Final Occupancy Grid Map
![Final Map](docs/final_map_obs.png)


## Code Reference
### master_robot.launch
This launch file was created in order to start all the necessary nodes (ultrasonic sensor reader, motor driver, imu sensor reader)
instead of launching them separately.

### mobile_cpp.launch
This is the launch file for wall following we use cpp in order to ensure that the code remains lightweight. 
However, due to actuator delays, we have added sleep commands so the hardware can catch up with the software.

###  EkfLocalization.launch
We estimate the robot's position based on the sensor data and movement.

### collision_avoidance.launch
Our collision avoidance algorithm integrates the Kalman filter and combines it with the potential field method of obstacle avoidance. 
In order to avoid local minima we have added adaptive gains that prioritize reaching the goal or avoiding the obstacle depending on the current position.

/*
 * Copyright 2025 Team X
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *
 *     http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 */

 #ifndef WALL_FOLLOWER_HPP
 #define WALL_FOLLOWER_HPP
 
 #include <ros/ros.h>
 #include <sensor_msgs/Range.h>
 #include <sensor_msgs/Imu.h>
 #include <geometry_msgs/Twist.h>
 
 class WallFollower
 {
 public:
     WallFollower(ros::NodeHandle& nh);
 
 private:
     // Subscribers
     ros::Subscriber sub_front_;
     ros::Subscriber sub_left_;
     ros::Subscriber sub_right_;
     ros::Subscriber sub_front_left_;
     ros::Subscriber sub_front_right_;
     ros::Subscriber sub_imu_;
 
     // Publisher
     ros::Publisher pub_cmd_vel_;
 
     // Callbacks
     void frontCallback(const sensor_msgs::Range::ConstPtr& msg);
     void leftCallback(const sensor_msgs::Range::ConstPtr& msg);
     void rightCallback(const sensor_msgs::Range::ConstPtr& msg);
     void frontLeftCallback(const sensor_msgs::Range::ConstPtr& msg);
     void frontRightCallback(const sensor_msgs::Range::ConstPtr& msg);
     void imuCallback(const sensor_msgs::Imu::ConstPtr& msg);
 
 };
 
 #endif // WALL_FOLLOWER_HPP
 
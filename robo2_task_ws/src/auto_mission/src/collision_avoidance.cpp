#include "ros/ros.h"
#include "geometry_msgs/Twist.h"
#include "sensor_msgs/Imu.h"
#include "sensor_msgs/Range.h"
#include <tf/tf.h>
#include "geometry_msgs/Pose2D.h"
#include <cmath>
#include <Eigen/Dense>
#include <string>
#include <fstream>

using namespace Eigen;
using namespace std;

Vector2d robot_pos;
Vector2d goal_pos;
Vector2d velocity;

double dt = 1.0 / 10.0; // 10 Hz
double imu_omega_z = 0.0;
double roll = 0.0, pitch = 0.0, yaw = 0.0;
double angular_velocity = 0.0;

float sonarF_val = 0.75, sonarFL_val = 0.75, sonarFR_val = 0.75,
      sonarL_val = 0.75, sonarR_val = 0.75;

vector<double> sonar_angles = {
    0.0,         // front
    M_PI / 4,    // front-left
    -M_PI / 4,   // front-right
    M_PI / 2,    // left
    -M_PI / 2    // right
};

vector<string> sonar_names = {
    "front",
    "front_left",
    "front_right",
    "left",
    "right"
};

geometry_msgs::Twist latest_cmd_vel;
sensor_msgs::Imu latest_imu;

// Potential field parameters
double Katt = 0.8;
double Krep = 0.8;
double obstacle_threshold = 0.6;
double max_velocity = 0.15;

double Krot = 0.6;
double max_angular_velocity = 2.0;

bool goal_reached = false;
bool returning_home = false;

// -------------------- LOG FILES -------------------

std::ofstream pose_log_file;
std::ofstream sonar_log_file;
std::string pose_log_filename = "robot_trajectory.log";
std::string sonar_log_filename = "sonar_data.log";

// -------------------- CALLBACKS --------------------

void frontCallback(const sensor_msgs::Range& msg) { sonarF_val = msg.range; }
void leftCallback(const sensor_msgs::Range& msg) { sonarL_val = msg.range; }
void rightCallback(const sensor_msgs::Range& msg) { sonarR_val = msg.range; }
void frontLeftCallback(const sensor_msgs::Range& msg) { sonarFL_val = msg.range; }
void frontRightCallback(const sensor_msgs::Range& msg) { sonarFR_val = msg.range; }

void cmdVelCallback(const geometry_msgs::Twist::ConstPtr& msg) {
    latest_cmd_vel = *msg;
}

void imuCallback(const sensor_msgs::Imu& msg) {
    tf::Quaternion q(
        msg.orientation.x,
        msg.orientation.y,
        msg.orientation.z,
        msg.orientation.w);
    tf::Matrix3x3 m(q);
    m.getRPY(roll, pitch, yaw);
    imu_omega_z = msg.angular_velocity.z;
}

double normalize_angle(double angle) {
    while (angle > M_PI)  angle -= 2 * M_PI;
    while (angle < -M_PI) angle += 2 * M_PI;
    return angle;
}

void logSonarData(double timestamp) {
    if (sonar_log_file.is_open()) {
        sonar_log_file << timestamp << "," 
                      << robot_pos.x() << "," << robot_pos.y() << "," << yaw << ","
                      << sonarF_val << "," << sonarFL_val << "," << sonarFR_val << ","
                      << sonarL_val << "," << sonarR_val << std::endl;
    }
}


// -------------------- POTENTIAL FIELD --------------------

void potential_field_avoidance(const Vector2d& robot_pos, const Vector2d& goal_pos,
                               const vector<double>& sonar_values,
                               Vector2d& velocity, double& angular_velocity) {
    // Attractive force
    Vector2d goal_direction = goal_pos - robot_pos;
    double distance_to_goal = goal_direction.norm();

    Vector2d attractive_force = Vector2d::Zero();
    if (distance_to_goal > 0.05) {  // slow stop threshold
        attractive_force = Katt * goal_direction.normalized();
    } else {
        velocity = Vector2d::Zero();
        angular_velocity = 0.0;
        return;
    }

    // Repulsive force
    Vector2d repulsive_force = Vector2d::Zero();
    for (size_t i = 0; i < sonar_values.size(); ++i) {
        double distance = sonar_values[i];
        if (distance < obstacle_threshold) {
            double angle = yaw + sonar_angles[i];
            double force_magnitude = Krep * pow((1.0 / distance - 1.0 / obstacle_threshold), 2);
            Vector2d obstacle_direction(cos(angle), sin(angle));
            repulsive_force += -force_magnitude * obstacle_direction;
        }
    }

    // Weight repulsion near the goal
    double rep_w = 1.0;
    if (distance_to_goal <= 0.6) {
        if (distance_to_goal <= 0.15) rep_w = 1.0;
        else {
            rep_w = (distance_to_goal - 0.2) / (0.6 - 0.2);
            rep_w = std::max(0.0, std::min(1.0, rep_w));
        }
    }

    Vector2d total_force = attractive_force + rep_w * repulsive_force;

    double desired_heading = atan2(total_force.y(), total_force.x());
    double heading_error = normalize_angle(desired_heading - yaw);

    angular_velocity = Krot * heading_error;
    if (fabs(angular_velocity) > max_angular_velocity) {
        angular_velocity = (angular_velocity > 0) ? max_angular_velocity : -max_angular_velocity;
    }

    double speed = total_force.norm();
    if (speed > max_velocity) speed = max_velocity;

    double align = cos(heading_error);
    if (align < 0.3) align = 0.3;

    double min_forward_velocity = 0.03;
    velocity.x() = std::max(speed * align, min_forward_velocity);
}


// -------------------- EKF POSE CALLBACK --------------------

void ekfCallback(const geometry_msgs::Pose2D::ConstPtr& msg) {
    robot_pos.x() = msg->x;
    robot_pos.y() = msg->y;
    yaw = msg->theta;

    // Log the pose
    if (pose_log_file.is_open()) {
        double current_time = ros::Time::now().toSec();
        pose_log_file << robot_pos.x() << "," << robot_pos.y() << "," << yaw << "," << current_time << std::endl;
    }
}


// -------------------- MAIN --------------------

int main(int argc, char** argv) {
    ros::init(argc, argv, "collision_avoidance");
    ros::NodeHandle nh;

    // Open log files
    pose_log_file.open(pose_log_filename.c_str());
    sonar_log_file.open(sonar_log_filename.c_str());
    
    if (!pose_log_file.is_open()) {
        ROS_ERROR_STREAM("Failed to open pose log file: " << pose_log_filename);
        return -1;
    }
    if (!sonar_log_file.is_open()) {
        ROS_ERROR_STREAM("Failed to open sonar log file: " << sonar_log_filename);
        return -1;
    }
    
    pose_log_file << "x,y,theta,timestamp" << std::endl;
    sonar_log_file << "timestamp,x,y,theta,sonar_front,sonar_front_left,sonar_front_right,sonar_left,sonar_right" << std::endl;


    ros::NodeHandle pnh("~");
    double goal_x, goal_y;
    pnh.getParam("goal_x", goal_x);
    pnh.getParam("goal_y", goal_y);
    goal_pos.x() = goal_x;
    goal_pos.y() = goal_y;
    goal_reached = false;

    ros::Subscriber ekf_state_sub    = nh.subscribe("/ekf_estimated_pose", 10, ekfCallback);
    ros::Subscriber cmd_vel_sub      = nh.subscribe("/cmd_vel", 10, cmdVelCallback);
    ros::Subscriber sub_front_       = nh.subscribe("/ultrasonic__hc_sr04/front",       10, frontCallback);
    ros::Subscriber sub_left_        = nh.subscribe("/ultrasonic__hc_sr04/left",        10, leftCallback);
    ros::Subscriber sub_right_       = nh.subscribe("/ultrasonic__hc_sr04/right",       10, rightCallback);
    ros::Subscriber sub_front_left_  = nh.subscribe("/ultrasonic__hc_sr04/front_left",  10, frontLeftCallback);
    ros::Subscriber sub_front_right_ = nh.subscribe("/ultrasonic__hc_sr04/front_right", 10, frontRightCallback);
    ros::Subscriber sub_imu_         = nh.subscribe("/imu_bno055/imu",                  10, imuCallback);

    ros::Publisher pub_cmd_vel_ = nh.advertise<geometry_msgs::Twist>("/cmd_vel", 10);

    int rate_hz = 10;
    nh.getParam("/collision_avoidance/rate", rate_hz);
    ros::Rate rate(rate_hz);

    ROS_INFO_STREAM("Collision avoidance node started...");
    ros::Duration(0.9).sleep();

    Vector2d home_pos(0.0, 0.0);  // starting point

    while (ros::ok()) {
        ros::spinOnce();

        vector<double> sonar_values = {sonarF_val, sonarFL_val, sonarFR_val, sonarL_val, sonarR_val};

	// Log sonar data
        double current_time = ros::Time::now().toSec();
        logSonarData(current_time);

        if (!goal_reached && !returning_home) {
            // Moving to the target
            potential_field_avoidance(robot_pos, goal_pos, sonar_values, velocity, angular_velocity);
            if ((robot_pos - goal_pos).norm() < 0.1) {
                ROS_INFO("Target reached. Preparing to return home...");
		ROS_INFO_STREAM("Error: (" << (robot_pos - goal_pos).norm() << ")");
                returning_home = true;
		ros::Duration(3).sleep();
            }
        } else if (returning_home) {
            // Smooth return to home with obstacle avoidance
            potential_field_avoidance(robot_pos, home_pos, sonar_values, velocity, angular_velocity);

            double distance_to_home = (robot_pos - home_pos).norm();
            if (distance_to_home < 0.05) {  // near enough
                ROS_INFO("Returned to home. Stopping.");
		ROS_INFO_STREAM("Error: (" << distance_to_home << ")");
                break;
            }
        }

        geometry_msgs::Twist cmd_vel_msg;
        cmd_vel_msg.linear.x = velocity.x();
        cmd_vel_msg.linear.y = 0.0;
        cmd_vel_msg.linear.z = 0.0;
        cmd_vel_msg.angular.x = 0.0;
        cmd_vel_msg.angular.y = 0.0;
        cmd_vel_msg.angular.z = angular_velocity;
        pub_cmd_vel_.publish(cmd_vel_msg);

        rate.sleep();
    }

    geometry_msgs::Twist stop_msg;
    stop_msg.linear.x = 0.0;
    stop_msg.angular.z = 0.0;
    pub_cmd_vel_.publish(stop_msg);

    // Close log files
    pose_log_file.close();
    sonar_log_file.close();

    ROS_INFO_STREAM("Mission complete. Robot stopped.");
    ROS_INFO_STREAM("Trajectory data saved to: " << pose_log_filename);
    ROS_INFO_STREAM("Sonar data saved to: " << sonar_log_filename);

    return 0;
}

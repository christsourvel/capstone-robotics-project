#include <ros/ros.h>
#include <std_msgs/Float64.h>
#include <boost/bind.hpp>
#include <sensor_msgs/JointState.h>
#include <sensor_msgs/Range.h>
#include <sensor_msgs/Imu.h>
#include <geometry_msgs/Twist.h>
#include "geometry_msgs/Pose2D.h"
#include <cmath>
#include <vector>
#include <iostream>
#include <fstream>

// -------------------- LOG FILES -------------------

std::ofstream pose_log_file;
std::ofstream sonar_log_file;
std::string pose_log_filename = "robot_trajectory.log";
std::string sonar_log_filename = "sonar_data.log";

// -------------------- LOGGING VARIABLES -------------------

double robot_x = 0.0, robot_y = 0.0, robot_theta = 0.0;  // pose placeholder

double normalize_angle(double angle) {
    while (angle > M_PI)  angle -= 2 * M_PI;
    while (angle < -M_PI) angle += 2 * M_PI;
    return angle;
}

void logSonarData(double timestamp,
                  double sonarF, double sonarFL, double sonarFR,
                  double sonarL, double sonarR) {
    if (sonar_log_file.is_open()) {
        sonar_log_file << timestamp << ","
                       << robot_x << "," << robot_y << "," << robot_theta << ","
                       << sonarF << "," << sonarFL << "," << sonarFR << ","
                       << sonarL << "," << sonarR << std::endl;
    }
}

void logPoseData(double timestamp) {
    if (pose_log_file.is_open()) {
        pose_log_file << robot_x << "," << robot_y << ","
                      << robot_theta << "," << timestamp << std::endl;
    }
}

// -------------------- CLASS -------------------

class MymobibotFollower {
private:
    // ROS node handle
    ros::NodeHandle nh_;
    
    // Publishers and Subscribers
    ros::Publisher velocity_pub_;
    ros::Subscriber joint_states_sub_;
    ros::Subscriber imu_sub_;
    ros::Subscriber sonar_front_sub_;
    ros::Subscriber sonar_frontleft_sub_;
    ros::Subscriber sonar_frontright_sub_;
    ros::Subscriber sonar_left_sub_;
    ros::Subscriber sonar_right_sub_;
    ros::Subscriber ekf_state_sub;

    // Messages
    geometry_msgs::Twist velocity_;
    sensor_msgs::JointState joint_states_;
    sensor_msgs::Imu imu_;
    sensor_msgs::Range sonar_F_, sonar_FL_, sonar_FR_, sonar_L_, sonar_R_;
    
    // State variables
    double imu_yaw_;
    double period_;
    ros::Rate pub_rate_;
    
    // Logging vectors (legacy, optional)
    std::vector<double> right_dist_log_;
    std::vector<double> front_dist_log_;
    std::vector<double> front_right_dist_log_;
    std::vector<double> front_left_dist_log_;
    std::vector<double> linear_vel_log_;
    std::vector<double> angular_vel_log_;
    std::vector<double> time_log_;
    double start_time_;
    
    // Control variables
    bool moving_forward_;
    bool moving_parallel_;
    bool turning_to_wall;
    bool follow_left_wall;
    double error_pos_prev_;
    ros::Time time_prev_, rotate_start_;
    
    double Kp_, Kd_;
public:
    MymobibotFollower(double rate) : 
        nh_(),
        pub_rate_(rate),
        imu_yaw_(0.0),
        moving_forward_(true),
        turning_to_wall(false),
        follow_left_wall(false),
        moving_parallel_(false),
        error_pos_prev_(0.0)
    {
        // Initialize publishers and subscribers
        velocity_pub_ = nh_.advertise<geometry_msgs::Twist>("/cmd_vel", 10);
        joint_states_sub_ = nh_.subscribe("/joint_states", 10, 
                                         &MymobibotFollower::jointStatesCallback, this);
        imu_sub_ = nh_.subscribe("/imu_bno055/imu", 1, &MymobibotFollower::imuCallback, this);
        sonar_front_sub_ = nh_.subscribe("/ultrasonic__hc_sr04/front", 10, 
                                        &MymobibotFollower::sonarFrontCallback, this);
        sonar_frontleft_sub_ = nh_.subscribe("/ultrasonic__hc_sr04/front_left", 10, 
                                           &MymobibotFollower::sonarFrontLeftCallback, this);
        sonar_frontright_sub_ = nh_.subscribe("/ultrasonic__hc_sr04/front_right", 10, 
                                            &MymobibotFollower::sonarFrontRightCallback, this);
        sonar_left_sub_ = nh_.subscribe("/ultrasonic__hc_sr04/left", 10, 
                                       &MymobibotFollower::sonarLeftCallback, this);
        sonar_right_sub_ = nh_.subscribe("/ultrasonic__hc_sr04/right", 10, 
                                        &MymobibotFollower::sonarRightCallback, this);
        ekf_state_sub    = nh_.subscribe("/ekf_estimated_pose", 10, &MymobibotFollower::ekfCallback, this);
        
        // Initialize variables
        period_ = 1.0 / rate;
        start_time_ = ros::Time::now().toSec();
        time_prev_ = ros::Time::now();

        nh_.param("Kp", Kp_, 0.3); 
        nh_.param("Kd", Kd_, 0.03);
	
        // Initialize velocity
        velocity_.linear.x = 0.0;
        velocity_.angular.z = 0.0;

    }
    
    // Quaternion to Euler conversion
    void quaternionToEuler(double w, double x, double y, double z, 
                          double& roll, double& pitch, double& yaw) {
        double sinr_cosp = 2 * (w * x + y * z);
        double cosr_cosp = 1 - 2 * (x * x + y * y);
        roll = std::atan2(sinr_cosp, cosr_cosp);
        
        double sinp = 2 * (w * y - z * x);
        if (std::abs(sinp) >= 1) {
            pitch = std::copysign(M_PI / 2, sinp);
        } else {
            pitch = std::asin(sinp);
        }
        
        double siny_cosp = 2 * (w * z + x * y);
        double cosy_cosp = 1 - 2 * (y * y + z * z);
        yaw = std::atan2(siny_cosp, cosy_cosp);
    }
    
    // Callback functions
    void jointStatesCallback(const sensor_msgs::JointState::ConstPtr& msg) {
        joint_states_ = *msg;
        // Optional: integrate odometry here for robot_x, robot_y
    }
    
    void imuCallback(const sensor_msgs::Imu::ConstPtr& msg) {
        imu_ = *msg;
        double roll, pitch;
        quaternionToEuler(msg->orientation.w, msg->orientation.x, 
                         msg->orientation.y, msg->orientation.z,
                         roll, pitch, imu_yaw_);
        robot_theta = imu_yaw_;   // Update logged theta
    }
    
    void sonarFrontCallback(const sensor_msgs::Range::ConstPtr& msg) {
        sonar_F_ = *msg;
    }
    
    void sonarFrontLeftCallback(const sensor_msgs::Range::ConstPtr& msg) {
        sonar_FL_ = *msg;
    }
    
    void sonarFrontRightCallback(const sensor_msgs::Range::ConstPtr& msg) {
        sonar_FR_ = *msg;
    }
    
    void sonarLeftCallback(const sensor_msgs::Range::ConstPtr& msg) {
        sonar_L_ = *msg;
    }
    
    void sonarRightCallback(const sensor_msgs::Range::ConstPtr& msg) {
        sonar_R_ = *msg;
    }

    // -------------------- EKF POSE CALLBACK --------------------

    void ekfCallback(const geometry_msgs::Pose2D::ConstPtr& msg) {
        // Update the global pose variables with EKF data
        robot_x = msg->x;
        robot_y = msg->y;
        robot_theta = msg->theta;

        // Log the pose
        if (pose_log_file.is_open()) {
            double current_time = ros::Time::now().toSec();
            pose_log_file << robot_x << "," << robot_y << "," << robot_theta << "," << current_time << std::endl;
        }
    }
    
    void publish() {
        // Set initial configuration
        velocity_.linear.x = 0.0;
        velocity_.angular.z = 0.0;
        
        ros::Duration(1.0).sleep(); // Wait 1 second
        ROS_INFO("The system is ready to execute your algorithm...");
        
        // Control parameters
        const double distance_safe = 0.25;
        
        ros::Time time_now = ros::Time::now();

        while (ros::ok()) {
            nh_.getParam("Kp", Kp_);
            nh_.getParam("Kd", Kd_);
            // Get sensor readings
            double sonar_front = sonar_F_.range;
            double sonar_right = sonar_R_.range;
            double sonar_left = sonar_L_.range;
            double sonar_front_right = sonar_FR_.range;
            double sonar_front_left = sonar_FL_.range;
            
            // Calculate time interval
            time_prev_ = time_now;
            time_now = ros::Time::now();
            double dt = (time_now - time_prev_).toSec();

            double current_time = ros::Time::now().toSec();
            logSonarData(current_time, sonar_front, sonar_front_left, sonar_front_right, sonar_left, sonar_right);
            logPoseData(current_time);
            
            // Wall following algorithm
            if (moving_forward_ && !turning_to_wall) {
                velocity_.linear.x = 0.1;
                velocity_.angular.z = 0.0;
		ROS_INFO("Moving forward.");

                if ((sonar_front < distance_safe + 0.05) || 
                    (sonar_front_right * std::cos(M_PI/4) < distance_safe + 0.05) ||
		    (sonar_front_left * std::cos(M_PI/4) < distance_safe + 0.05)) {
                    velocity_.linear.x = 0.0;
                    velocity_.angular.z = 0.0;
		    
		    velocity_pub_.publish(velocity_);
		    ros::Duration(0.9).sleep();

		    follow_left_wall = (sonar_front_left > sonar_front_right); // an 1 tote CCW
		    ROS_INFO("I detect an obstacle!!!!!! I will start rotation.");
		    
		    if (follow_left_wall){
		    	ROS_INFO("CCW movement!");	
		    }
		    else{
		    	ROS_INFO("CW movement!");
		    }

		    turning_to_wall = true;
		    rotate_start_ = ros::Time::now();
                    moving_forward_ = false;
                    //moving_parallel_ = true;
                }
            }
            
	    if (turning_to_wall){
		ros::Duration rotate_time(2.5);
		if ((ros::Time::now() - rotate_start_) < rotate_time){
			velocity_.linear.x = 0.02;
			velocity_.angular.z = follow_left_wall ? M_PI/3 : -M_PI/3;
		}else{
			turning_to_wall = false;
			moving_parallel_ = true;
			ROS_INFO("First rotation done!!!!");
		}
	    }

            if (moving_parallel_ && !turning_to_wall) {
		ROS_INFO("Trying to move pararell with the walls.");
	 
		double error_pos, error_der, omega;

		// PD control for wall following
                if (follow_left_wall){
		 	error_pos = (distance_safe - sonar_right) + 
                                  (sonar_right - sonar_front_right * std::sin(M_PI/4));   
                	error_der = (error_pos - error_pos_prev_) / dt;
                	omega = (Kp_ * error_pos + Kd_ * error_der);
			if (omega >0) omega += 0.01;
			
		}
		else{
			error_pos = (distance_safe - sonar_left) + 
			       	(sonar_left - sonar_front_left * std::sin(M_PI/4));

                	error_der = (error_pos - error_pos_prev_) / dt;
                	omega = -(Kp_ * error_pos + Kd_ * error_der);

			if (omega <0) omega -= 0.01;
		}

		//omega = std::max(std::min(omega, 1.0), -1.0);
		velocity_.angular.z = omega;

		if (fabs(error_pos) > 0.1)
			velocity_.linear.x = 0.1;
		else
			velocity_.linear.x = 0.1;
                error_pos_prev_ = error_pos;
                
                // Handle corners
               	if ((sonar_front < distance_safe + 0.05) || 
                    (sonar_front_left * std::cos(M_PI/4) < distance_safe - 0.05) ||
		    (sonar_front_right * std::cos(M_PI/4) < distance_safe - 0.05)) {
                    velocity_.linear.x = 0.02;
                    velocity_.angular.z = follow_left_wall ? M_PI/3 : -M_PI/3;

		    velocity_pub_.publish(velocity_);
                    ros::Duration(0.3).sleep();
		}
            }
            
            // Publish velocity commands
            velocity_pub_.publish(velocity_);
            
            // Process ROS callbacks
            ros::spinOnce();
            pub_rate_.sleep();
        }
    }
    
    void turnOff() {
        velocity_.linear.x = 0.0;
        velocity_.angular.z = 0.0;        
        ROS_INFO("Shutdown detected. Saving data...");
        
        if (!time_log_.empty()) {
            ROS_INFO("Total runtime: %.2f seconds", time_log_.back());
            ROS_INFO("Data points collected: %zu", time_log_.size());
        }

        // Close log files
        pose_log_file.close();
        sonar_log_file.close();
    }
};

// -------------------- MAIN -------------------

int main(int argc, char** argv) {
    ros::init(argc, argv, "follower_node");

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

    ros::NodeHandle nh;
    double rate;
    nh.param("/rate", rate, 10.0); 
    
    MymobibotFollower follower(rate);
    
    ros::AsyncSpinner spinner(1);
    spinner.start();

    try {
        follower.publish();
    } catch (const std::exception& e) {
        ROS_ERROR("Exception in wall follower: %s", e.what());
    }
    
    follower.turnOff();     
    return 0;
}

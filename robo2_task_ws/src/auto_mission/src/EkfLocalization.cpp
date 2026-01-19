#include "ros/ros.h"
#include "geometry_msgs/Twist.h"
#include "sensor_msgs/Imu.h"
#include "sensor_msgs/Range.h"
#include <tf/tf.h>
#include "geometry_msgs/Pose2D.h"
#include <cmath>
#include <Eigen/Dense>

using namespace Eigen;
using namespace std;

/* Run the node with:
rosrun auto_mission EkfLocalization
logging automatically to ../logs/pose_log.csv
*/

Vector3d x_est(0.0, 0.0, 0.0);                  // Estimated state: [x, y, theta]
Matrix3d P_est = Matrix3d::Identity() * 0.01;   // Covariance matrix
double dt = 1.0 / 10.0;                         // 10 Hz as in random_walker.cpp
double imu_omega_z = 0.0;
double roll = 0.0, pitch = 0.0, yaw = 0.0;

// Initialize sonar values
float sonarF_val = 0.75, sonarFL_val = 0.75, sonarFR_val = 0.75, 
      sonarL_val = 0.75, sonarR_val = 0.75;


vector<double> sonar_angles = {
    0.0,         // front
    M_PI / 4,    // front-left
    -M_PI / 4,   // front-right
    M_PI / 2,    // left
    -M_PI / 2    // right
};

geometry_msgs::Twist latest_cmd_vel;
sensor_msgs::Imu latest_imu;

void sonarFrontCallback(const sensor_msgs::Range& msg){

   sonarF_val = msg.range;
   //ROS_INFO_STREAM("Front Sonar's indication: "<<sonarF_val);
}

void sonarFrontLeftCallback(const sensor_msgs::Range& msg){

   sonarFL_val = msg.range;
   //ROS_INFO_STREAM("Front-Left Sonar's indication: "<<sonarFL_val);
}

void sonarFrontRightCallback(const sensor_msgs::Range& msg){

   sonarFR_val = msg.range;
   //ROS_INFO_STREAM("Front-Right Sonar's indication: "<<sonarFR_val);
}

void sonarLeftCallback(const sensor_msgs::Range& msg){

   sonarL_val = msg.range;
   //ROS_INFO_STREAM("Left Sonar's indication: "<<sonarL_val);
}

void sonarRightCallback(const sensor_msgs::Range& msg){

   sonarR_val = msg.range;
   //ROS_INFO_STREAM("Right Sonar's indication: "<<sonarR_val);
}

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

  ROS_INFO_STREAM("IMU Yaw (theta): " << yaw << " rad");
  ROS_INFO_STREAM("IMU Angular Velocity (omega_z): " << imu_omega_z << " rad/s");
}

double deg2rad(const int deg){

  double rad = deg * (M_PI/180);

  return rad;
}

double normalize_angle(double angle) {
    while (angle > M_PI)  angle -= 2 * M_PI;
    while (angle < -M_PI) angle += 2 * M_PI;
    return angle;
}

void ekf_predict(double v, double omega) {
    double theta = x_est(2);

    // Predict state
    x_est(0) += v * cos(theta) * dt;
    x_est(1) += v * sin(theta) * dt;
    x_est(2) += omega * dt;  
    x_est(2) = normalize_angle(x_est(2)); // Normalize theta inside [-π, π]

    // Jacobian of motion model
    Matrix3d F;
    F << 1, 0, -v * sin(theta) * dt,
         0, 1,  v * cos(theta) * dt,
         0, 0, 1;

    // Process noise
    Matrix2d Q;
    Q << 0.1*0.1, 0,
         0,    0.1*0.1;

    Matrix<double, 3, 2> L;
    L << cos(theta)*dt, 0, // ebgala ta dt 1.dt
         sin(theta)*dt, 0, // 1.dt
         0, dt; 		// 2.dt

    // Covariance update
    P_est = F * P_est * F.transpose() + L * Q * L.transpose();
}

// Helper function to compute sonar predictions
VectorXd computeSonarPrediction(const Vector3d& x) {
    VectorXd z_pred(5);
    double x_pos = x(0);
    double y_pos = x(1);
    double theta = x(2);
    double max_range = 2.0; 

    for (int i = 0; i < 5; i++) {
        double angle = theta + sonar_angles[i];
        double dx = cos(angle);
        double dy = sin(angle);

        double t_max = max_range;

        if (fabs(dx) < 1e-8) dx = 1e-8;  // For stability in division
        if (fabs(dy) < 1e-8) dy = 1e-8;

        // Updated map boundaries for 3x3 square centered at (0,0)
        double t_xmin = (-1.5 - x_pos) / dx;
        double t_xmax = ( 1.5 - x_pos) / dx;
        if (t_xmin > t_xmax) swap(t_xmin, t_xmax);

        double t_ymin = (-1.5 - y_pos) / dy;
        double t_ymax = ( 1.5 - y_pos) / dy;
        if (t_ymin > t_ymax) swap(t_ymin, t_ymax);

        double t_entry = max(t_xmin, t_ymin);
        double t_exit  = min(t_xmax, t_ymax);

        if (t_entry >= 0 && t_entry <= t_exit)
            z_pred(i) = min(t_entry, max_range);
        else
            z_pred(i) = max_range;
    }

    return z_pred;
}

void ekf_update(double theta_imu, const vector<double>& sonar_ranges) {
    const int M = 6;  // 5 sonars + 1 IMU
    double max_range = 2.0;
    double ignore_threshold = 1.99;  // Sonar readings above this value will be ignored

    VectorXd z(M);
    for (int i = 0; i < 5; i++) {
        z(i) = sonar_ranges[i];
    }
    z(5) = normalize_angle(theta_imu);

    // Predicted measurements
    VectorXd z_pred(M);
    VectorXd sonar_pred = computeSonarPrediction(x_est);
    for (int i = 0; i < 5; i++) {
        z_pred(i) = sonar_pred(i);
    }
    z_pred(5) = x_est(2); // predicted yaw

    // Jacobian H (numerical for sonar, analytical for IMU)
    MatrixXd H(M, 3);
    double eps = 1e-6;

    for (int i = 0; i < 3; i++) {
        Vector3d x_eps = x_est;
        x_eps(i) += eps;
        VectorXd z_eps = computeSonarPrediction(x_eps);
        for (int j = 0; j < 5; j++) {
            H(j, i) = (z_eps(j) - sonar_pred(j)) / eps;
        }
    }
    H.row(5) << 0, 0, 1;

    // Measurement noise
    MatrixXd R = MatrixXd::Identity(M, M); // * (0.01 * 0.01); // Given sonar noise
    R(5, 5) = 0.002 * 0.002; // IMU yaw noise

    // Innovation 
    VectorXd y = z - z_pred;
    y(5) = normalize_angle(y(5));

    // Handle sonar readings near max range and gate unexpected obstacles
    double gating_threshold = 0.2; // meters
    double large_noise_value = 1.0;
    for (int i = 0; i < 5; i++) {
        if (z(i) >= ignore_threshold) {
            R(i, i) = large_noise_value;           
            y(i) = 0.0;                            // set zero innovation (basically no correction)
        } else if (z(i) < z_pred(i) - gating_threshold) {
            // Unexpected obstacle detected (reading much shorter than predicted)
            R(i, i) = large_noise_value;           // Increase measurement noise
            y(i) = 0.0;                            // Ignore this measurement in the update
        }
    }

    // EKF update
    MatrixXd S = H * P_est * H.transpose() + R;
    MatrixXd K = P_est * H.transpose() * S.inverse();

    x_est += K * y;
    x_est(2) = normalize_angle(x_est(2));

    Matrix3d I = Matrix3d::Identity();
    P_est = (I - K * H) * P_est;
}




int main(int argc, char** argv) {
    ros::init(argc, argv, "ekf_localization");
    ros::NodeHandle nh;

    ros::Subscriber cmd_vel_sub = nh.subscribe("/cmd_vel", 1, cmdVelCallback);
    ros::Subscriber imu_sub = nh.subscribe("/imu_bno055/imu", 1, imuCallback);
    ros::Subscriber sonar_sub_0 = nh.subscribe("/ultrasonic__hc_sr04/front", 1, sonarFrontCallback);
    ros::Subscriber sonar_sub_1 = nh.subscribe("/ultrasonic__hc_sr04/front_left", 1, sonarFrontLeftCallback);
    ros::Subscriber sonar_sub_2 = nh.subscribe("/ultrasonic__hc_sr04/front_right", 1, sonarFrontRightCallback);
    ros::Subscriber sonar_sub_3 = nh.subscribe("/ultrasonic__hc_sr04/left", 1, sonarLeftCallback);
    ros::Subscriber sonar_sub_4 = nh.subscribe("/ultrasonic__hc_sr04/right", 1, sonarRightCallback);


    ros::Publisher ekf_pub;
    ekf_pub = nh.advertise<geometry_msgs::Pose2D>("/ekf_estimated_pose", 1);

    int rate_hz = 10;
    nh.getParam("/ekf_localization/rate", rate_hz);
    ros::Rate rate(rate_hz);

    ROS_INFO_STREAM("EKF localization node started...");

    while (ros::ok()) {
        ros::spinOnce();

        double v = latest_cmd_vel.linear.x;
        //double omega = latest_cmd_vel.angular.z;
        
	//bool blocked = (sonarF_val < 0.18) || (sonarFL_val < 0.18) || (sonarFR_val < 0.18);
	//bool turning = std::fabs(imu_omega_z) > 0.25;  //tune
	//if ((blocked && v > 0.0) || turning) v = 0.0;
	
	double omega = imu_omega_z;  // Instead of latest_cmd_vel.angular.z
        double theta_imu = yaw;

        ROS_INFO_STREAM("Current linear velocity (v): " << v << " m/s");
        ROS_INFO_STREAM("Current angular velocity (omega): " << omega << " rad/s");
        //ROS_INFO_STREAM("Current IMU theta (yaw): " << theta_imu << " rad");

        ekf_predict(v, omega);

        vector<double> sonar_values = {
            sonarF_val, sonarFL_val, sonarFR_val, sonarL_val, sonarR_val
        };

        ekf_update(theta_imu, sonar_values);

        geometry_msgs::Pose2D pose_msg;
        pose_msg.x = x_est(0);
        pose_msg.y = x_est(1);
        pose_msg.theta = x_est(2);
        ekf_pub.publish(pose_msg);


        ROS_INFO_STREAM("Estimated Pose -> x: " << x_est(0)
                        << ", y: " << x_est(1)
                        << ", theta: " << x_est(2));

        
        rate.sleep();
    }

    return 0;
}

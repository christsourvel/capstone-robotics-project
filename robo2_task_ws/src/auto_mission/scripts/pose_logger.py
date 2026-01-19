#!/usr/bin/env python3

import rospy
import csv
from geometry_msgs.msg import Pose2D
import os
import time

log_dir = os.path.join(os.path.dirname(__file__), '../logs')
os.makedirs(log_dir, exist_ok=True)
timestamp = time.strftime("%Y%m%d_%H%M%S")
logfile_path = os.path.join(log_dir, f'pose_log_{timestamp}.csv')
logfile = open(logfile_path, "w")
writer = csv.writer(logfile)
writer.writerow(["time", "x_est", "y_est", "theta_est"])

ekf_pose = None

def ekf_callback(msg):
    global ekf_pose
    ekf_pose = msg

def logger():
    rospy.init_node("pose_logger", anonymous=True)
    rospy.Subscriber("/ekf_estimated_pose", Pose2D, ekf_callback)

    rate = rospy.Rate(10)

    while not rospy.is_shutdown():
        if ekf_pose:
            writer.writerow([
                rospy.get_time(),
                ekf_pose.x, ekf_pose.y, ekf_pose.theta
            ])
        rate.sleep()

    logfile.close()

if __name__ == "__main__":
    logger()
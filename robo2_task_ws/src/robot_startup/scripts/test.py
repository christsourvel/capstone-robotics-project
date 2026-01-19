#!/usr/bin/env python3
import rospy
from geometry_msgs.msg import Twist
import time
def move_square():
    pub = rospy.Publisher('/cmd_vel', Twist, queue_size=10)

    move = Twist()
    turn = Twist()

    move.linear.x = 0.5
    move.angular.z = 0.0
    turn.linear.x = 0.0
    turn.angular.z = 1.0
    rate = rospy.Rate(10)

    for i in range(4):
        rospy.loginfo("Moving forward...")
        t0 = time.time()
        while time.time() - t0 < 3.0:
            pub.publish(move)
            rate.sleep()

        rospy.loginfo("Turning...")
        t0 = time.time()
        while time.time() - t0 < 3.0:
            pub.publish(turn)
            rate.sleep()
    rospy.loginfo("End of square")
    stop = Twist()
    pub. publish(stop)
    rospy.sleep(1.0)

if __name__ == '__main__':
    rospy.init_node("test")
    rospy.loginfo("hello")
    rospy.logwarn("hello this is a warning")
    move_square()
    rospy.sleep(1.0)

    rospy.loginfo("END")

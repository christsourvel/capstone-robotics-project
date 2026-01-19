#!/usr/bin/env python3

import rospy, roslib
import operator
import time as t
import math
import numpy as np
import copy

from imu__lsm9ds1.msg import IMU_LSM9DS1

import board
import adafruit_lsm9ds1

class _lsm9ds1_:
    def __init__(self,rate):

        i2c = board.I2C()
        self.sensor = adafruit_lsm9ds1.LSM9DS1_I2C(i2c)

        #ROS publisher
        tpcname_pub = '/imu__lsm9ds1/data'
        self.imu__pub = rospy.Publisher(tpcname_pub, IMU_LSM9DS1, queue_size=1)

        self.pub_rate = rospy.Rate(rate)

        self.publish()

    def check_validity(self,vec,val):
        if any(x==None for x in val):
            val = copy.copy(vec[-1])
        return val

    def publish(self):

        msg_ = IMU_LSM9DS1()
        msg_.header.frame_id = "IMU_LSM9DS1"

        t.sleep(2)

        while not rospy.is_shutdown():

            sensor_data = self.sensor

            msg_.header.stamp = rospy.Time.now()
            # Temperature (celcius)
            msg_.temperature.data = sensor_data.temperature
            # Accelerometer (m/s^2)
            msg_.accelerometer.x, msg_.accelerometer.y, msg_.accelerometer.z = sensor_data.acceleration
            # Gyroscope (rad/sec)
            msg_.gyroscope.x, msg_.gyroscope.y, msg_.gyroscope.z = sensor_data.gyro
            # Magnetometer (gauss)
            msg_.magnetometer.x, msg_.magnetometer.y, msg_.magnetometer.z = sensor_data.magnetic

            self.imu__pub.publish(msg_)
            self.pub_rate.sleep()

    # def handle_srv(self, req):
    #
    #     var = srv_()
    #     return srv_Response(var)

    def turn_off(self):
        pass

def read_sensor_py():
    # Starts a new node
    rospy.init_node('read_sensor_node', anonymous=True)

    # Read from Parameter Server
    rate = rospy.get_param("~rate")
    # Create bno055 object
    lsm9ds1 = _lsm9ds1_(rate)
    #Handle shutdown
    rospy.on_shutdown(lsm9ds1.turn_off)
    rospy.spin()

if __name__ == '__main__':
    try:
        read_sensor_py()
    except rospy.ROSInterruptException:
        pass

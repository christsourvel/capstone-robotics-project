#!/usr/bin/env python3

import rospy, roslib
import operator
import time as t
import math
import numpy as np
import copy

from std_msgs.msg import Header, Int8
from geometry_msgs.msg import Point, Vector3, Vector3Stamped, Quaternion, QuaternionStamped
from sensor_msgs.msg import Imu

import board
import adafruit_bno055

class _bno055_:
    def __init__(self,do_calibration,rate):

        i2c = board.I2C()
        self.sensor = adafruit_bno055.BNO055_I2C(i2c)

        if do_calibration:
            self.sensor.offsets_accelerometer = (36, -27, -25) #(-29, -49, -31)
            self.sensor.offsets_gyroscope = (-2, -2, 0) #(-2, -1, 0)
            self.sensor.offsets_magnetometer = (143, 636, -387) #(73, 556, -321)

        self.last_val = 0xFFFF

        self.vec_size = 5 # number of latest measurements for applying median filter

        #ROS publisher
        tpcname_pub = '/imu_bno055/temperature'
        self.temp_pub = rospy.Publisher(tpcname_pub, Int8, queue_size=1)

        tpcname_pub = '/imu_bno055/accelerometer'
        self.accel_pub = rospy.Publisher(tpcname_pub, Vector3Stamped, queue_size=1)

        tpcname_pub = '/imu_bno055/magnetometer'
        self.magn_pub = rospy.Publisher(tpcname_pub, Vector3Stamped, queue_size=1)

        tpcname_pub = '/imu_bno055/gyroscope'
        self.gyro_pub = rospy.Publisher(tpcname_pub, Vector3Stamped, queue_size=1)

        tpcname_pub = '/imu_bno055/euler_angle'
        self.euler_pub = rospy.Publisher(tpcname_pub, Vector3Stamped, queue_size=1)

        tpcname_pub = '/imu_bno055/quaternion'
        self.quat_pub = rospy.Publisher(tpcname_pub, QuaternionStamped, queue_size=1)

        tpcname_pub = '/imu_bno055/linear_acceleration'
        self.linaccel_pub = rospy.Publisher(tpcname_pub, Vector3Stamped, queue_size=1)

        tpcname_pub = '/imu_bno055/gravity'
        self.grav_pub = rospy.Publisher(tpcname_pub, Vector3Stamped, queue_size=1)

        tpcname_pub = '/imu_bno055/imu'
        self.imu_pub = rospy.Publisher(tpcname_pub, Imu, queue_size=1)

        #ROS subscriber
        # tpcname_sub = '/template_topic_sub'
        # self.topic_sub = rospy.Subscriber(tpcname_sub, topic_sub_type, self.template_callback, queue_size=1)
        #ROS service
        # srvname = '/template_srv'
        # self.magtracker_srv = rospy.Service(srvname, srv_, self.handle_srv)

        pub_rate = rospy.Rate(rate)

        self.publish(do_calibration,pub_rate)

    # def template_callback(self, msg):
    #     """ ROS callback """
    #     pass

    def temperature(self):
        #global last_val  # pylint: disable=global-statement
        result = self.sensor.temperature
        if abs(result - self.last_val) == 128:
            result = self.sensor.temperature
            if abs(result - self.last_val) == 128:
                return 0b00111111 & result
        self.last_val = result
        return result

    def check_validity(self,vec,val):
        if any(x==None for x in val):
            val = copy.copy(vec[-1])
        return val

    def filter_median(self,vec,val):
        vec = np.concatenate((vec,[val]),axis=0)
        vec = vec[1:]
        val = np.median(vec,axis=0)
        return vec,val

    def filter_lp_runavg(self,val_avg,val): # running average for low-pass filtering
        frac = 0.0
        val = frac*np.asarray(val_avg) + (1-frac)*np.asarray(val)
        return val

    def post_process(self,val,vec,data):
        val_avg = val
        val = data
        val = self.check_validity(vec,val)
        vec,val = self.filter_median(vec,val)
        val = self.filter_lp_runavg(val_avg,val)
        return val, vec

    def publish(self,do_calibration,pub_rate):

        t.sleep(2)

        header = Header()
        header.seq = 0

        temp_msg = Int8()

        accel_msg = Vector3Stamped()
        accel_msg.header.seq = 0
        accel_msg.header.frame_id = "accelerometer_(m/s^2)"

        magn_msg = Vector3Stamped()
        magn_msg.header.seq = 0
        magn_msg.header.frame_id = "magnetometer_(microteslas)"

        gyro_msg = Vector3Stamped()
        gyro_msg.header.seq = 0
        gyro_msg.header.frame_id = "gyroscope_(rad/sec)"

        euler_msg = Vector3Stamped()
        euler_msg.header.seq = 0
        euler_msg.header.frame_id = "euler_angle_(degrees)"

        quat_msg = QuaternionStamped()
        quat_msg.header.seq = 0
        quat_msg.header.frame_id = "quaternion"

        linaccel_msg = Vector3Stamped()
        linaccel_msg.header.seq = 0
        linaccel_msg.header.frame_id = "linear_acceleration_(m/s^2)"

        grav_msg = Vector3Stamped()
        grav_msg.header.seq = 0
        grav_msg.header.frame_id = "gravity_(m/s^2)"

        imu_msg = Imu()
        imu_msg.header.seq = 0
        imu_msg.header.frame_id = "base_link"

        #imu_msg

        calibration_not_completed = True
        init_completed = False
        while not rospy.is_shutdown():

            if do_calibration and calibration_not_completed:
                print(self.sensor.calibration_status, end = "\r")
                # sys, gyro, accel, mag
                if self.sensor.calibrated:
                    print("IMU bno055 CALIBRATION COMPLETED")
                    print("Accelerometer Offsets: ",str(self.sensor.offsets_accelerometer))
                    print("Gyroscope Offsets: ",str(self.sensor.offsets_gyroscope))
                    print("Magnetometer Offsets: ",str(self.sensor.offsets_magnetometer))
                    calibration_not_completed = False

            if not do_calibration or not calibration_not_completed:
                if not init_completed:

                    print("Press ENTER when the robot is still...", end =" ")
                    input("")
                    print("[OK]")

                    sensor_data = self.sensor
                    time_cur = rospy.Time.now()

                    accel_val = sensor_data.acceleration
                    accel_vec = np.repeat([np.copy(accel_val)],self.vec_size,axis=0)

                    magn_val = sensor_data.magnetic
                    magn_vec = np.repeat([np.copy(magn_val)],self.vec_size,axis=0)

                    gyro_val = sensor_data.gyro
                    gyro_vec = np.repeat([np.copy(gyro_val)],self.vec_size,axis=0)

                    euler_val = sensor_data.euler
                    euler_vec = np.repeat([np.copy(euler_val)],self.vec_size,axis=0)

                    quat_val = sensor_data.quaternion
                    quat_vec = np.repeat([np.copy(quat_val)],self.vec_size,axis=0)

                    linaccel_val = sensor_data.linear_acceleration
                    linaccel_vec = np.repeat([np.copy(linaccel_val)],self.vec_size,axis=0)

                    grav_val = sensor_data.gravity
                    grav_vec = np.repeat([np.copy(grav_val)],self.vec_size,axis=0)

                    init_completed = True

                else:

                    time_prev = time_cur

                    sensor_data = self.sensor
                    time_cur = rospy.Time.now()
                    dtime = (time_cur.secs + time_cur.nsecs/1e9) - (time_prev.secs + time_prev.nsecs/1e9)

                    temp_msg = Int8(sensor_data.temperature)
                    self.temp_pub.publish(temp_msg)

                    accel_msg.header.seq += 1
                    accel_msg.header.stamp = time_cur
                    accel_val, accel_vec = self.post_process(accel_val,accel_vec,sensor_data.acceleration)
                    accel_msg.vector = Vector3( *accel_val )
                    self.accel_pub.publish(accel_msg)

                    magn_msg.header.seq += 1
                    magn_msg.header.stamp = time_cur
                    magn_val, magn_vec = self.post_process(magn_val,magn_vec,sensor_data.magnetic)
                    magn_msg.vector = Vector3( *magn_val )
                    self.magn_pub.publish(magn_msg)

                    gyro_msg.header.seq += 1
                    gyro_msg.header.stamp = time_cur
                    gyro_val, gyro_vec = self.post_process(gyro_val,gyro_vec,sensor_data.gyro)
                    gyro_msg.vector = Vector3( *gyro_val )
                    self.gyro_pub.publish(gyro_msg)

                    euler_msg.header.seq += 1
                    euler_msg.header.stamp = time_cur
                    euler_val, euler_vec = self.post_process(euler_val,euler_vec,sensor_data.euler)
                    # euler_msg.vector = Vector3( *euler_val )
                    euler_msg.vector.z = euler_val[0]
                    euler_msg.vector.y = euler_val[1]
                    euler_msg.vector.x = euler_val[2]
                    self.euler_pub.publish(euler_msg)

                    quat_msg.header.seq += 1
                    quat_msg.header.stamp = time_cur
                    quat_val, quat_vec = self.post_process(quat_val,quat_vec,sensor_data.quaternion)
                    if np.linalg.norm(quat_val)!=0:
                        quat_val = quat_val / np.linalg.norm(quat_val)
                    # quat_msg.quaternion = Quaternion( *quat_val )
                    quat_msg.quaternion.w = quat_val[0]
                    quat_msg.quaternion.x = quat_val[1]
                    quat_msg.quaternion.y = quat_val[2]
                    quat_msg.quaternion.z = quat_val[3]
                    self.quat_pub.publish(quat_msg)

                    linaccel_msg.header.seq += 1
                    linaccel_msg.header.stamp = time_cur
                    linaccel_val, linaccel_vec = self.post_process(linaccel_val,linaccel_vec,sensor_data.linear_acceleration)
                    linaccel_msg.vector = Vector3( *linaccel_val )
                    self.linaccel_pub.publish(linaccel_msg)

                    grav_msg.header.seq += 1
                    grav_msg.header.stamp = time_cur
                    grav_val, grav_vec = self.post_process(grav_val,grav_vec,sensor_data.gravity)
                    grav_msg.vector = Vector3( *grav_val )
                    self.grav_pub.publish(grav_msg)

                    imu_msg.header.seq += 1
                    imu_msg.header.stamp = time_cur
                    # imu_msg.orientation = Quaternion( *sensor_data.quaternion )
                    imu_msg.orientation.w = quat_val[0]
                    imu_msg.orientation.x = quat_val[1]
                    imu_msg.orientation.y = quat_val[2]
                    imu_msg.orientation.z = quat_val[3]
                    imu_msg.orientation_covariance = [0.0159, 0.0, 0.0, 0.0, 0.0159, 0.0, 0.0, 0.0, 0.0159]
                    imu_msg.angular_velocity = Vector3( *gyro_val )
                    imu_msg.angular_velocity_covariance = [0.04, 0.0, 0.0, 0.0, 0.04, 0.0, 0.0, 0.0, 0.04]
                    imu_msg.linear_acceleration = Vector3( *accel_val )
                    imu_msg.linear_acceleration_covariance = [0.017, 0.0, 0.0, 0.0, 0.017, 0.0, 0.0, 0.0, 0.017]
                    self.imu_pub.publish(imu_msg)

                    pub_rate.sleep()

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
    do_calibration = rospy.get_param("~do_calibration")
    rate = rospy.get_param("~rate")
    # Create bno055 object
    bno055 = _bno055_(do_calibration,rate)
    #Handle shutdown
    rospy.on_shutdown(bno055.turn_off)
    rospy.spin()

if __name__ == '__main__':
    try:
        read_sensor_py()
    except rospy.ROSInterruptException:
        pass

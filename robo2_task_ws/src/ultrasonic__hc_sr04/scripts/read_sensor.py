#!/usr/bin/env python3
import rospy
from sensor_msgs.msg import Range
import RPi.GPIO as GPIO
import time
import signal
import sys
import math


# use Raspberry Pi board pin numbers
GPIO.setmode(GPIO.BCM)
# time for sensor to settle
SENSOR_SETTLE_TIME = 0.00001
# sonic speed (343 m/s)
SONIC_SPEED = 343
# list of sonars
sonars = []

def close(signal, frame):
	print("Closing sonars... \n ")
	GPIO.cleanup()
	sys.exit(0)

signal.signal(signal.SIGINT, close)


def define_sonars():

	trigger_pin = rospy.get_param("~trigger_pin")
	echo_pin = rospy.get_param("~echo_pin")
    # sonar1 with pin configuration (HEIGHT)
	sonar1 = {'ID': 1, 'TRIG': trigger_pin, 'ECHO': echo_pin }
	sonars.append(sonar1) # add to the list
    # sonar2 with pin configuration (LEFT)
    #sonar2 = {'ID': 2, 'TRIG': 27, 'ECHO': 22 }
    #sonars.append(sonar2) # add to the list

def init_sonars():

    if len(sonars) > 0:
        for sonar_current in sonars:

            #Sonar's trig pins should be out
            GPIO.setup( sonar_current['TRIG'], GPIO.OUT )
            GPIO.output( sonar_current['TRIG'], False)

            #Sonar's echo pins shoud be in
            GPIO.setup( sonar_current['ECHO'], GPIO.IN )

            time.sleep(0.1)


def read_sonar(sonar_id):

	sonar_current = sonars[sonar_id - 1]
	pinTrigger = sonar_current['TRIG']
	pinEcho = sonar_current['ECHO']

	# set Trigger to HIGH
	GPIO.output(pinTrigger, True)
	# set Trigger after 0.01ms to LOW
	time.sleep(SENSOR_SETTLE_TIME)
	GPIO.output(pinTrigger, False)
	#startTime = time.time()
	#stopTime = time.time()
	counter = 0
	# save start time
	while 0 == GPIO.input(pinEcho):
		counter += 1
		if counter > 10000:
			print("Jumping current measurement...")
			break
		pass
	startTime = time.time()
	counter = 0
	# save time of arrival
	while 1 == GPIO.input(pinEcho):
		pass
	stopTime = time.time()

	# time difference between start and arrival
	TimeElapsed = stopTime - startTime
	# multiply with the sonic speed and
	# divide by 2, because there and back
	distance = (TimeElapsed * SONIC_SPEED) / 2
	return distance

def publish_sonar():
	rospy.init_node('sensor_publisher', anonymous=True)
	config = rospy.get_param('~config')
	topicname = "/ultrasonic__hc_sr04/" + config
	pub = rospy.Publisher(topicname, Range, queue_size=1)

	#initialize sonars
	define_sonars()
	init_sonars()

	#rospy.init_node('sonar_publisher', anonymous=True)
	rate = rospy.Rate(10) # 10hz
	sensor_measurement = Range()
	sensor_measurement.header.frame_id = "hc_sr04__" + config
	sensor_measurement.min_range = 0.02
	sensor_measurement.max_range = 3.5
	while not rospy.is_shutdown():

		sensor_measurement.header.seq+= 1
		sensor_measurement.header.stamp = rospy.get_rostime()

		meas = read_sonar(1)

		if meas >= sensor_measurement.max_range:
			sensor_measurement.range = 3.5
		else:
			sensor_measurement.range = meas

		pub.publish(sensor_measurement)
		rate.sleep()

if __name__ == '__main__':
	try:
		publish_sonar()
	except rospy.ROSInterruptException:
		# disable GPIO
		GPIO.cleanup()
		pass

#!/usr/bin/env python
# license removed for brevity
import rospy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
x_value = 0
y_value = 0
def callback(msg):
    global x_value
    global y_value
    x_value = msg.pose.pose.position.x
    y_value = msg.pose.pose.position.y
def talker():
    rospy.init_node('controller', anonymous=True)
    pub = rospy.Publisher('/cmd_vel', Twist, queue_size=10)
    sub = rospy.Subscriber('/odometry/filtered', Odometry, callback)
    rate = rospy.Rate(10)
    msg = Twist()
    global x_value
    global y_value
    rospy.sleep(1.0)
    start_x = x_value
    while not rospy.is_shutdown():

        distance_moved = x_value - start_x
        if distance_moved < 1.0:
           msg.linear.x=0.2
           msg.angular.z=0.0
        else:
	   msg.linear.x=0.0
           msg.angular.z = 0.0
           pub.publish(msg)
           rospy.loginfo("reach 1m")
           break
        pub.publish(msg)
        rate.sleep()
if __name__ == '__main__':
    try:
        talker()
    except rospy.ROSInterruptException:
        pass

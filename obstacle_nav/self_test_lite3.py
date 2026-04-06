#!/usr/bin/env python3
import time

import rospy
from geometry_msgs.msg import Twist
from std_msgs.msg import Bool


def publish_for(pub, duration, vx=0.0, vy=0.0, wz=0.0, hz=20.0):
    rate = rospy.Rate(hz)
    twist = Twist()
    twist.linear.x = vx
    twist.linear.y = vy
    twist.angular.z = wz
    end_t = time.time() + duration
    while not rospy.is_shutdown() and time.time() < end_t:
        pub.publish(twist)
        rate.sleep()


def wait_for_subscriber(pub, max_wait=3.0):
    end_t = time.time() + max_wait
    while time.time() < end_t and not rospy.is_shutdown():
        if pub.get_num_connections() > 0:
            return True
        time.sleep(0.1)
    return False


def main():
    rospy.init_node("self_test_lite3", anonymous=False)
    cmd_pub = rospy.Publisher("/cmd_vel", Twist, queue_size=10)
    estop_pub = rospy.Publisher("/estop", Bool, queue_size=5)

    time.sleep(0.8)
    if not wait_for_subscriber(cmd_pub):
        raise SystemExit("no /cmd_vel subscriber, please start lite3_bridge.py first")

    estop_pub.publish(Bool(data=False))
    rospy.loginfo("forward test")
    publish_for(cmd_pub, 1.0, vx=0.15)
    publish_for(cmd_pub, 0.8)

    rospy.loginfo("yaw test")
    publish_for(cmd_pub, 1.0, wz=0.2)
    publish_for(cmd_pub, 0.8)

    rospy.loginfo("lateral test")
    publish_for(cmd_pub, 1.0, vy=0.10)
    publish_for(cmd_pub, 0.8)

    rospy.loginfo("estop test")
    estop_pub.publish(Bool(data=True))
    time.sleep(0.5)
    estop_pub.publish(Bool(data=False))
    publish_for(cmd_pub, 0.5)
    rospy.loginfo("self test finished")


if __name__ == "__main__":
    main()

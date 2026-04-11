#!/usr/bin/env python3

import rospy
from geometry_msgs.msg import Twist


def publish_for(pub, vx, wz, duration, hz=20):
    rate = rospy.Rate(hz)
    msg = Twist()
    msg.linear.x = vx
    msg.angular.z = wz
    ticks = int(duration * hz)
    for _ in range(max(1, ticks)):
        pub.publish(msg)
        rate.sleep()


def stop(pub):
    pub.publish(Twist())


def main():
    rospy.init_node("turtle_run_driver")
    pub = rospy.Publisher("/turtle1/cmd_vel", Twist, queue_size=10)
    rospy.sleep(1.0)

    rospy.loginfo("开始执行 run 轨迹")
    # 轨迹分段: 前进 + 转弯, 形成稳定可复现路径
    publish_for(pub, 2.0, 0.0, 2.0)
    publish_for(pub, 2.0, 1.2, 1.6)
    publish_for(pub, 2.0, 0.0, 1.8)
    publish_for(pub, 2.0, -1.2, 1.5)
    publish_for(pub, 2.0, 0.0, 2.0)

    stop(pub)
    rospy.loginfo("run 轨迹执行完毕")


if __name__ == "__main__":
    main()

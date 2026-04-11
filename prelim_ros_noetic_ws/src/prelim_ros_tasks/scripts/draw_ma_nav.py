#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import math
import rospy
import actionlib
from actionlib_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseWithCovarianceStamped, Quaternion
from move_base_msgs.msg import MoveBaseAction, MoveBaseGoal
import tf


def q_from_yaw(yaw):
    q = tf.transformations.quaternion_from_euler(0.0, 0.0, yaw)
    return Quaternion(x=q[0], y=q[1], z=q[2], w=q[3])


class MaNavigator:
    def __init__(self):
        self.frame_id = rospy.get_param("~frame_id", "map")
        self.wait_server_sec = float(rospy.get_param("~wait_server_sec", 30.0))
        self.goal_timeout_sec = float(rospy.get_param("~goal_timeout_sec", 90.0))
        self.start_x = float(rospy.get_param("~start_x", 0.0))
        self.start_y = float(rospy.get_param("~start_y", 0.0))
        self.start_yaw_deg = float(rospy.get_param("~start_yaw_deg", 0.0))
        self.scale = float(rospy.get_param("~scale", 1.0))
        self.pause_sec = float(rospy.get_param("~pause_sec", 0.8))

        self.client = actionlib.SimpleActionClient("/move_base", MoveBaseAction)
        self.initialpose_pub = rospy.Publisher("/initialpose", PoseWithCovarianceStamped, queue_size=1, latch=True)

    def publish_initial_pose(self):
        msg = PoseWithCovarianceStamped()
        msg.header.frame_id = self.frame_id
        msg.header.stamp = rospy.Time.now()
        msg.pose.pose.position.x = self.start_x
        msg.pose.pose.position.y = self.start_y
        msg.pose.pose.orientation = q_from_yaw(math.radians(self.start_yaw_deg))
        msg.pose.covariance[0] = 0.2
        msg.pose.covariance[7] = 0.2
        msg.pose.covariance[35] = 0.2
        self.initialpose_pub.publish(msg)
        rospy.loginfo("已发布初始位姿")

    def make_goal(self, x, y, yaw_deg):
        goal = MoveBaseGoal()
        goal.target_pose.header.frame_id = self.frame_id
        goal.target_pose.header.stamp = rospy.Time.now()
        goal.target_pose.pose.position.x = x
        goal.target_pose.pose.position.y = y
        goal.target_pose.pose.orientation = q_from_yaw(math.radians(yaw_deg))
        return goal

    def send_goal_and_wait(self, x, y, yaw_deg):
        goal = self.make_goal(x, y, yaw_deg)
        self.client.send_goal(goal)
        ok = self.client.wait_for_result(rospy.Duration(self.goal_timeout_sec))
        if not ok:
            self.client.cancel_goal()
            rospy.logerr("导航超时: x=%.2f y=%.2f", x, y)
            return False
        state = self.client.get_state()
        if state != GoalStatus.SUCCEEDED:
            rospy.logerr("导航失败, state=%d, x=%.2f y=%.2f", state, x, y)
            return False
        rospy.loginfo("到达: x=%.2f y=%.2f yaw=%.1f", x, y, yaw_deg)
        rospy.sleep(self.pause_sec)
        return True

    def run(self):
        rospy.loginfo("等待 /move_base ...")
        if not self.client.wait_for_server(rospy.Duration(self.wait_server_sec)):
            rospy.logerr("等待 /move_base 超时")
            return 1

        self.publish_initial_pose()
        rospy.sleep(1.0)

        # “马”字笔画关键点，按比例缩放后依次导航
        base_points = [
            (0.0, 0.0, 0),
            (1.4, 0.0, 0),
            (1.4, 0.6, 90),
            (0.3, 0.6, 180),
            (0.3, 1.2, 90),
            (1.3, 1.2, 0),
            (1.3, 1.8, 90),
            (0.0, 1.8, 180),
            (0.5, 1.0, -45),
            (1.3, 0.2, -45),
        ]

        for px, py, yaw in base_points:
            x = self.start_x + px * self.scale
            y = self.start_y + py * self.scale
            if not self.send_goal_and_wait(x, y, yaw):
                return 2

        rospy.loginfo("马字轨迹导航完成")
        return 0


def main():
    rospy.init_node("draw_ma_nav")
    nav = MaNavigator()
    code = nav.run()
    raise SystemExit(code)


if __name__ == "__main__":
    main()

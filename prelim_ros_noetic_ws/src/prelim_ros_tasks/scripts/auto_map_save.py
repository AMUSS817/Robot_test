#!/usr/bin/env python3

import os
import subprocess
import rospy
from nav_msgs.msg import OccupancyGrid


class AutoMapSaver:
    def __init__(self):
        self.map_topic = rospy.get_param("~map_topic", "/map")
        self.save_path = rospy.get_param("~save_path", "")
        self.delay_sec = float(rospy.get_param("~delay_sec", 3.0))
        self.saved = False
        self.first_map_time = None
        self.sub = rospy.Subscriber(self.map_topic, OccupancyGrid, self.cb, queue_size=1)

    def cb(self, _msg):
        if self.saved:
            return
        if self.first_map_time is None:
            self.first_map_time = rospy.Time.now().to_sec()
            rospy.loginfo("首次收到地图，准备自动保存")
            return

        if rospy.Time.now().to_sec() - self.first_map_time < self.delay_sec:
            return

        if not self.save_path:
            rospy.logerr("未设置~save_path，无法自动保存地图")
            self.saved = True
            return

        map_dir = os.path.dirname(self.save_path)
        if map_dir and not os.path.isdir(map_dir):
            os.makedirs(map_dir)

        cmd = ["rosrun", "map_server", "map_saver", "-f", self.save_path]
        rospy.loginfo("执行地图保存: %s", " ".join(cmd))
        try:
            subprocess.check_call(cmd)
            rospy.loginfo("地图已保存到: %s(.yaml/.pgm)", self.save_path)
        except subprocess.CalledProcessError as exc:
            rospy.logerr("地图保存失败: %s", str(exc))
        self.saved = True


def main():
    rospy.init_node("auto_map_save")
    saver = AutoMapSaver()
    rospy.loginfo("自动地图保存节点启动")
    rospy.spin()


if __name__ == "__main__":
    main()

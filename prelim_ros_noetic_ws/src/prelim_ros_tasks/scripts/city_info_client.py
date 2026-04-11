#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import sys
import rospy
from prelim_ros_tasks.srv import CityInfo


def main():
    rospy.init_node("city_info_client", anonymous=True)
    service_name = rospy.get_param("~service_name", "/city_info_query")

    if len(sys.argv) < 2:
        rospy.logerr("用法: rosrun prelim_ros_tasks city_info_client.py 城市名")
        sys.exit(1)

    city = sys.argv[1].strip()
    rospy.wait_for_service(service_name)

    try:
        query = rospy.ServiceProxy(service_name, CityInfo)
        resp = query(city)
    except rospy.ServiceException as exc:
        rospy.logerr("服务调用失败: %s", str(exc))
        sys.exit(2)

    print("--------------------")
    print("请求城市: %s" % city)
    if resp.found:
        print("查询结果: 成功")
        print("邮政编码: %s" % resp.postal_code)
        print("位置: %s" % resp.location)
    else:
        print("查询结果: 失败")
    print("服务消息: %s" % resp.message)
    print("--------------------")


if __name__ == "__main__":
    main()

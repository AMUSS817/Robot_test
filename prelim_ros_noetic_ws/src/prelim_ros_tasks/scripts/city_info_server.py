#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import rospy
from prelim_ros_tasks.srv import CityInfo, CityInfoResponse


CITY_DB = {
    "广州": ("510000", "广东省"),
    "成都": ("610000", "四川省"),
    "首尔": ("04547", "韩国"),
    "悉尼": ("2000", "澳大利亚"),
    "纽约": ("10001", "美国"),
    "杭州": ("310000", "浙江省"),
    "卑尔根": ("5003", "挪威"),
    "普洱": ("665000", "云南省"),
    "西安": ("710000", "陕西省"),
    "景德镇": ("333000", "江西省"),
}


def normalize_city_name(city):
    return city.strip()


def handle_city_query(req):
    city = normalize_city_name(req.city)
    if city in CITY_DB:
        postal_code, location = CITY_DB[city]
        msg = "查询成功: 城市=%s, 邮政编码=%s, 位置=%s" % (city, postal_code, location)
        rospy.loginfo(msg)
        return CityInfoResponse(
            found=True,
            postal_code=postal_code,
            location=location,
            message=msg,
        )

    msg = "未查询到城市: %s" % city
    rospy.logwarn(msg)
    return CityInfoResponse(found=False, postal_code="", location="", message=msg)


def main():
    rospy.init_node("city_info_server")
    service_name = rospy.get_param("~service_name", "/city_info_query")
    rospy.Service(service_name, CityInfo, handle_city_query)
    rospy.loginfo("城市查询服务已启动: %s", service_name)
    rospy.spin()


if __name__ == "__main__":
    main()
